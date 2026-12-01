"""
Pieces shared by both MPCs (docs/model_and_mpc.md, "Shared pieces"): the decision variables, the
RK4 model constraints, the limits, the input-smoothing cost, warm starts, solver-failure handling,
and the per-step log.

A controller subclasses MPCBase and fills in `_cost` (the objective without J_smooth) and, if it
needs them, `_extra_constraints`, `_before_solve` and `_after_solve`. Calling the controller,
`u = mpc(t, s)`, runs one solve and returns the first input, so it plugs into Simulator.run.
"""
import time

import casadi as ca
import numpy as np

from ..model import params as P
from ..model.dynamics import make_rk4_step

# Input-smoothing weights R = diag(r_t, r_alpha), in joules per (unit change)^2. Same for both MPCs.
# Tuned 2026-12-01 on the rising-air and mixed cases with actuator lag: a heavier alpha weight
# removes chatter and does not cost the energy MPC any energy.
R_SMOOTH = np.array([100.0, 20000.0])

# Both MPCs plan with V >= V_MIN + V_BACKOFF: the actuator lag and the wind error carry the real
# plane a little past whatever the plan says, and V_MIN is what the plane must actually respect.
V_BACKOFF = 0.3

IPOPT_OPTIONS = {
    "expand": True,
    "print_time": False,
    "ipopt.print_level": 0,
    "ipopt.sb": "yes",
    "ipopt.max_iter": 300,
    "ipopt.tol": 1e-6,
    "ipopt.acceptable_tol": 1e-4,
    "ipopt.acceptable_iter": 5,
}


def smooth_pos(a, eps=1.0):
    """Smooth max(a, 0) (within about eps)."""
    return 0.5 * (a + ca.sqrt(a**2 + eps**2))


class MPCBase:
    """Nonlinear MPC on the forecast-only RK4 model, solved with IPOPT through casadi.Opti.

    forecast: WindField the controller plans with. goal: (x_G, z_G). u_prev: the input being
    applied before the first solve (the trim input for a start in trim).
    """
    name = "base"

    def __init__(self, forecast, goal, u_prev, N=P.N, dt=P.DT, R=R_SMOOTH,
                 soft_limits=True, slack_weight=1e4, ipopt_options=None):
        self.forecast, self.goal = forecast, (float(goal[0]), float(goal[1]))
        self.N, self.dt = N, dt
        self.F = make_rk4_step(forecast, dt)
        self.u_prev = np.asarray(u_prev, float)
        self.plan_S = self.plan_U = None
        self.rows = []

        opti = self.opti = ca.Opti()
        S, U = opti.variable(4, N + 1), opti.variable(2, N)
        s0, up = opti.parameter(4), opti.parameter(2)
        self.S, self.U, self.p_s0, self.p_uprev = S, U, s0, up

        # ---- model and inputs
        opti.subject_to(S[:, 0] == s0)
        for k in range(N):
            opti.subject_to(S[:, k + 1] == self.F(S[:, k], U[:, k]))
        opti.subject_to(opti.bounded(P.DT_MIN, U[0, :], P.DT_MAX))
        opti.subject_to(opti.bounded(P.ALPHA_MIN, U[1, :], P.ALPHA_MAX))
        dU = ca.horzcat(U[:, 0] - up, U[:, 1:] - U[:, :-1])
        for i in range(2):
            opti.subject_to(opti.bounded(-P.DU_MAX[i], dU[i, :], P.DU_MAX[i]))

        # ---- state limits from step 1 (step 0 is the measured state)
        # soft_limits: each limit may bend by a slack variable at a large cost (exact penalty: when
        # the limits can be met, the slack is zero). This keeps the problem solvable when the wind
        # error or the actuator lag pushes the measured state onto a limit.
        # Goal cone: the altitude gap to the goal may be at most R_G/2 + CONE_SLOPE * (horizontal gap
        # still ahead). The window only sees about 125 m ahead and the plane cannot turn back, so
        # without this a plane that climbs in rising air can pass the goal too high to recover.
        V, z, gam, x = S[2, 1:], S[1, 1:], S[3, 1:], S[0, 1:]
        cone = P.R_G / 2 + P.CONE_SLOPE * smooth_pos(self.goal[0] - x)
        lims = [(P.V_MIN + V_BACKOFF - V), (V - P.V_MAX), (P.Z_MIN - z), (z - P.Z_MAX),
                (gam - P.GAMMA_MAX), (-P.GAMMA_MAX - gam),
                (z - self.goal[1] - cone), (self.goal[1] - z - cone)]
        scale = [1.0, 1.0, 1.0, 1.0, 0.1, 0.1, 1.0, 1.0]   # m/s, m, rad -> similar sizes
        self.slack = None
        if soft_limits:
            self.slack = opti.variable(len(lims), N)
            opti.subject_to(ca.vec(self.slack) >= 0)
            for i, g in enumerate(lims):
                opti.subject_to(g / scale[i] <= self.slack[i, :])
            J_slack = slack_weight * (ca.sum1(ca.sum2(self.slack))
                                      + ca.sum1(ca.sum2(self.slack**2)))
        else:
            for g in lims:
                opti.subject_to(g <= 0)
            J_slack = 0

        # ---- cost
        R = np.asarray(R, float)
        self.J_smooth = ca.sum2(R[0] * dU[0, :]**2 + R[1] * dU[1, :]**2)
        self._extra_constraints()
        self.J_main = self._cost()
        opti.minimize(self.J_main + self.J_smooth + J_slack)
        opti.solver("ipopt", dict(IPOPT_OPTIONS, **(ipopt_options or {})))

    # ---------------------------------------------------------------- to be filled by subclasses
    def _cost(self):
        raise NotImplementedError

    def _extra_constraints(self):
        pass

    def _before_solve(self, t, s):
        pass

    def _after_solve(self, sol, row):
        pass

    # ---------------------------------------------------------------- helpers
    def rollout(self, s, U):
        """States from s under inputs U (2 x N) with the forecast model."""
        S = np.zeros((4, U.shape[1] + 1))
        S[:, 0] = s
        for k in range(U.shape[1]):
            S[:, k + 1] = np.array(self.F(S[:, k], U[:, k])).ravel()
        return S

    def _initial_guess(self, s):
        if self.plan_U is None:
            U = np.tile(self.u_prev[:, None], (1, self.N))
        else:                                           # shift the last plan one step
            U = np.hstack([self.plan_U[:, 1:], self.plan_U[:, -1:]])
        return self.rollout(s, U), U

    # ---------------------------------------------------------------- one MPC step
    def __call__(self, t, s):
        s = np.asarray(s, float)
        opti = self.opti
        S0, U0 = self._initial_guess(s)
        opti.set_value(self.p_s0, s)
        opti.set_value(self.p_uprev, self.u_prev)
        opti.set_initial(self.S, S0)
        opti.set_initial(self.U, U0)
        if self.slack is not None:
            opti.set_initial(self.slack, 0)
        self._before_solve(t, s)

        t0 = time.perf_counter()
        try:
            sol = opti.solve_limited()
            stats = opti.stats()
            status = stats.get("return_status", "")
            ok = bool(stats.get("success")) or status == "Solved_To_Acceptable_Level"
        except RuntimeError as err:                      # e.g. NaN in the model evaluation
            sol, status, ok = None, f"error: {err}"[:80], False
        solve_time = time.perf_counter() - t0

        row = {"t": t, "solve_time": solve_time, "success": ok, "status": status,
               "iterations": opti.stats().get("iter_count", -1) if sol is not None else -1}
        if ok:
            self.plan_U = np.array(sol.value(self.U)).reshape(2, self.N)
            self.plan_S = np.array(sol.value(self.S)).reshape(4, self.N + 1)
            row["slack_max"] = float(np.max(sol.value(self.slack))) if self.slack is not None else 0.0
            self._after_solve(sol, row)
            u = self.plan_U[:, 0]
        else:
            # Fall back to the next input of the last good plan (or hold the last input).
            U = U0
            self.plan_U, self.plan_S = U, self.rollout(s, U)
            row["slack_max"] = np.nan
            self._after_solve(None, row)
            u = U[:, 0]
        u = np.clip(u, [P.DT_MIN, P.ALPHA_MIN], [P.DT_MAX, P.ALPHA_MAX])
        row["u"] = u.copy()
        row["plan_S"] = self.plan_S.T.copy()            # (N+1, 4) predicted states
        self.rows.append(row)
        self.u_prev = u
        return u

    def log(self):
        """The controller's log as arrays (one row per MPC step), for Log.ctrl."""
        if not self.rows:
            return {}
        keys = [k for k in self.rows[0] if k != "status"]
        out = {k: np.array([r.get(k, np.nan) for r in self.rows]) for k in keys}
        out["status"] = np.array([r["status"] for r in self.rows])
        return out
