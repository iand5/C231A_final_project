"""
Pitch angle as a state, pitch rate as the input; no actuator lag.

    state  s = [x, z, V, gamma, theta]        input u = [delta_t, q]
    alpha  = theta - gamma                     (point mass: the angle of attack is pitch minus path)
    theta' = q,   |q| <= Q_MAX = 20 deg/s      (hard bound on the input)
    alpha_min <= theta - gamma <= alpha_max    (soft state limit, like the other limits)

The other four equations are the flightlab point-mass model with alpha = theta - gamma, so inside a
0.5 s step alpha now changes smoothly instead of jumping. The simulated plane uses the same model
with no lag (the input is held for each 0.5 s step and integrated with 0.02 s RK4 substeps).

Logs keep the usual layout so the plots and videos work unchanged:
    log.s     (n, 4)  [x, z, V, gamma]
    log.u     (n, 2)  commanded [delta_t, q]
    log.u_act (n, 2)  [delta_t, alpha]   (alpha = theta - gamma, so theta = alpha + gamma)

Controllers:
    PitchWO     Baseline_wind_optimized on this model, with J_smooth (R_SMOOTH on throttle and alpha change)
    PitchRatio  the ratio-cost energy MPC (experiments/ratio_cost.py), eta_ref once per flight, no J_smooth
    PitchLineZW follows the straight start-to-goal line at the still-air best-range speed V_C
    PitchLineWO follows the same line at the speed to fly for the measured wind
Nothing in flightlab/ is changed.
"""
import time

import casadi as ca
import numpy as np

from flightlab.model import params as P
import os

from flightlab.model.dynamics import f as f4, make_rhs
from flightlab.mpc.baseline import BaselineWindOptimized, BaselineZeroWindOptimized
from flightlab.mpc.common import IPOPT_OPTIONS, R_SMOOTH, V_BACKOFF, MPCBase, smooth_pos
from flightlab.simulator import Log, Simulator
from experiments.ratio_cost import RatioEnergyMPC

Q_MAX = np.deg2rad(20.0)     # pitch-rate limit [rad/s]


# ------------------------------------------------------------------ model
def make_rhs5(field, name="rhs5"):
    """(s5, u, q_err, qdot_err) -> (sdot5, P_b, w, wdot); u = [delta_t, pitch rate]."""
    r4 = make_rhs(field, name + "_4")
    s, u = ca.SX.sym("s", 5), ca.SX.sym("u", 2)
    e, ed = ca.SX.sym("q", 4), ca.SX.sym("qdot", 4)
    sd4, Pb, w, wd = r4(s[0:4], ca.vertcat(u[0], s[4] - s[3]), e, ed)
    return ca.Function(name, [s, u, e, ed], [ca.vertcat(sd4, u[1]), Pb, w, wd])


# With alpha = theta - gamma the flight-path angle settles on its own with a time constant of about
# 0.15 s (lift grows as gamma falls behind theta). One RK4 step of 0.5 s is unstable for that
# (|lambda h| > 2.8), so the MPC model takes SUBSTEPS RK4 steps per 0.5 s control step.
SUBSTEPS = 5


def make_rk4_step5(field, dt=P.DT, substeps=SUBSTEPS):
    rhs = make_rhs5(field)
    s, u, z4 = ca.SX.sym("s", 5), ca.SX.sym("u", 2), ca.DM.zeros(4)
    h, x = dt / substeps, s
    for _ in range(substeps):
        k1 = rhs(x, u, z4, z4)[0]
        k2 = rhs(x + h / 2 * k1, u, z4, z4)[0]
        k3 = rhs(x + h / 2 * k2, u, z4, z4)[0]
        k4 = rhs(x + h * k3, u, z4, z4)[0]
        x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return ca.Function("f_d5", [s, u], [x])


def make_rk4_step5_w(dt=P.DT, substeps=SUBSTEPS):
    """(s5, u, w) -> s5_next with a uniform wind w = [w_x, w_z] held over the step (no wind field)."""
    s, u, w = ca.SX.sym("s", 5), ca.SX.sym("u", 2), ca.SX.sym("w", 2)
    z2 = ca.DM.zeros(2)

    def rhs(x):
        return ca.vertcat(f4(x[0:4], ca.vertcat(u[0], x[4] - x[3]), w, z2), u[1])
    h, x = dt / substeps, s
    for _ in range(substeps):
        k1 = rhs(x)
        k2 = rhs(x + h / 2 * k1)
        k3 = rhs(x + h / 2 * k2)
        k4 = rhs(x + h * k3)
        x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return ca.Function("f_d5w", [s, u, w], [x])


# What the MPC's prediction model knows about the wind:
#   "measured"  only the wind measured at the plane now, held constant over the horizon (default)
#   "forecast"  the forecast wind map along the predicted path (the earlier setup)
PREDICT_WIND = os.environ.get("PREDICT_WIND", "measured")


def start(s0_4, u0_alpha):
    """5-state start and the first input [delta_t, 0] from a trim state and trim input."""
    s5 = np.append(np.asarray(s0_4, float), u0_alpha[1] + s0_4[3])
    return s5, np.array([u0_alpha[0], 0.0])


# ------------------------------------------------------------------ MPC base
class PitchMPCBase(MPCBase):
    """MPCBase on the 5-state model. Subclass costs that use S[0:4] and U[0] work unchanged."""

    def __init__(self, forecast, goal, u_prev, N=P.N, dt=P.DT, R=None,
                 soft_limits=True, slack_weight=1e4, ipopt_options=None):
        self.forecast, self.goal = forecast, (float(goal[0]), float(goal[1]))
        self.N, self.dt = N, dt
        self.predict_wind = PREDICT_WIND
        if self.predict_wind == "measured":
            Fw = make_rk4_step5_w(dt)
            self._w_model = np.zeros(2)
            self.F = lambda s, u: Fw(s, u, self._w_model)
        else:
            self.F = make_rk4_step5(forecast, dt)
        self.u_prev = np.asarray(u_prev, float)
        self.plan_S = self.plan_U = None
        self.rows = []

        opti = self.opti = ca.Opti()
        S, U = opti.variable(5, N + 1), opti.variable(2, N)
        s0, up = opti.parameter(5), opti.parameter(2)
        self.S, self.U, self.p_s0, self.p_uprev = S, U, s0, up

        opti.subject_to(S[:, 0] == s0)
        if self.predict_wind == "measured":
            self.p_w = opti.parameter(2)
            for k in range(N):
                opti.subject_to(S[:, k + 1] == Fw(S[:, k], U[:, k], self.p_w))
        else:
            for k in range(N):
                opti.subject_to(S[:, k + 1] == self.F(S[:, k], U[:, k]))
        opti.subject_to(opti.bounded(P.DT_MIN, U[0, :], P.DT_MAX))
        opti.subject_to(opti.bounded(-Q_MAX, U[1, :], Q_MAX))
        dT = ca.horzcat(U[0, 0] - up[0], U[0, 1:] - U[0, :-1])
        opti.subject_to(opti.bounded(-P.DU_MAX[0], dT, P.DU_MAX[0]))

        V, z, gam, x, th = S[2, 1:], S[1, 1:], S[3, 1:], S[0, 1:], S[4, 1:]
        alpha = th - gam
        cone = P.R_G / 2 + P.CONE_SLOPE * smooth_pos(self.goal[0] - x)
        lims = [(P.V_MIN + V_BACKOFF - V), (V - P.V_MAX), (P.Z_MIN - z), (z - P.Z_MAX),
                (gam - P.GAMMA_MAX), (-P.GAMMA_MAX - gam),
                (z - self.goal[1] - cone), (self.goal[1] - z - cone),
                (alpha - P.ALPHA_MAX), (P.ALPHA_MIN - alpha)]
        scale = [1.0, 1.0, 1.0, 1.0, 0.1, 0.1, 1.0, 1.0, 0.1, 0.1]
        self.slack = None
        if soft_limits:
            self.slack = opti.variable(len(lims), N)
            opti.subject_to(ca.vec(self.slack) >= 0)
            for i, g in enumerate(lims):
                opti.subject_to(g / scale[i] <= self.slack[i, :])
            J_slack = slack_weight * (ca.sum1(ca.sum2(self.slack)) + ca.sum1(ca.sum2(self.slack**2)))
        else:
            for g in lims:
                opti.subject_to(g <= 0)
            J_slack = 0

        # J_smooth on throttle change and alpha change per step (alpha from the states), with the
        # same weights as flightlab's R_SMOOTH when R is given; R=None or zeros turns it off.
        R = np.zeros(2) if R is None else np.asarray(R, float)
        al = S[4, :] - S[3, :]
        self.J_smooth = ca.sum2(R[0] * dT**2 + R[1] * (al[1:] - al[:-1])**2)
        self._extra_constraints()
        self.J_main = self._cost()
        opti.minimize(self.J_main + self.J_smooth + J_slack)
        opti.solver("ipopt", dict(IPOPT_OPTIONS, **(ipopt_options or {})))

    def rollout(self, s, U):
        S = np.zeros((5, U.shape[1] + 1))
        S[:, 0] = s
        for k in range(U.shape[1]):
            S[:, k + 1] = np.array(self.F(S[:, k], U[:, k])).ravel()
        return S

    def __call__(self, t, s):
        s = np.asarray(s, float)
        opti = self.opti
        if self.predict_wind == "measured":
            wm = getattr(self, "_w_meas", None)
            self._w_model = np.mean(wm, axis=0) if wm else np.zeros(2)
            opti.set_value(self.p_w, self._w_model)
        S0, U0 = self._initial_guess(s)
        if not np.all(np.isfinite(S0)):                     # shifted plan blew up: hold level
            U0 = np.tile(np.array([self.u_prev[0], 0.0])[:, None], (1, self.N))
            S0 = self.rollout(s, U0)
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
        except RuntimeError as err:
            sol, status, ok = None, f"error: {err}"[:80], False
        row = {"t": t, "solve_time": time.perf_counter() - t0, "success": ok, "status": status,
               "iterations": opti.stats().get("iter_count", -1) if sol is not None else -1}
        if ok:
            self.plan_U = np.array(sol.value(self.U)).reshape(2, self.N)
            self.plan_S = np.array(sol.value(self.S)).reshape(5, self.N + 1)
            row["slack_max"] = float(np.max(sol.value(self.slack))) if self.slack is not None else 0.0
            self._after_solve(sol, row)
            u = self.plan_U[:, 0]
        else:
            U = U0
            self.plan_U, self.plan_S = U, self.rollout(s, U)
            row["slack_max"] = np.nan
            self._after_solve(None, row)
            u = U[:, 0]
        u = np.clip(u, [P.DT_MIN, -Q_MAX], [P.DT_MAX, Q_MAX])
        row["u"] = u.copy()
        row["plan_S"] = self.plan_S.T[:, :4].copy()        # (N+1, 4) for the videos
        row["theta"] = float(s[4])
        self.rows.append(row)
        self.u_prev = u
        return u


class PitchWO(BaselineWindOptimized, PitchMPCBase):
    """WO baseline on the pitch-rate model (its LQR end weight is still computed on the alpha model).
    Keeps J_smooth (R_SMOOTH on throttle and alpha change): without it, it chatters in rising air."""
    name = "Baseline_wind_optimized_pitch"

    def __init__(self, *a, **kw):
        kw.setdefault("R", R_SMOOTH)
        super().__init__(*a, **kw)


class PitchRatio(RatioEnergyMPC, PitchMPCBase):
    name = "energy_ratio_pitch"


class LineMixin:
    """Baseline tracking cost with the altitude target on the straight line from the start to the
    goal (instead of the goal altitude everywhere):
        e_k = [z_k - z_line(x_k), V_k - V_ref, gamma_k - gamma_line]
        z_line(x) = z_0 + (x - x_0) (z_G - z_0) / (x_G - x_0),   gamma_line = atan of that slope
    start = (x_0, z_0). When the start and goal altitudes are equal this is the goal altitude."""

    def __init__(self, forecast, goal, u_prev, start=(0.0, 100.0), **kw):
        self.start = (float(start[0]), float(start[1]))
        super().__init__(forecast, goal, u_prev, **kw)

    def _cost(self):
        self.p_vref = self.opti.parameter(1, self.N + 1)
        S = self.S
        (x0, z0), (xG, zG) = self.start, self.goal
        slope = (zG - z0) / (xG - x0)
        E = ca.vertcat(S[1, :] - (z0 + (S[0, :] - x0) * slope), S[2, :] - self.p_vref,
                       S[3, :] - np.arctan(slope))
        J = 0
        for k in range(1, self.N):
            J += ca.bilin(self.Q, E[:, k], E[:, k])
        return J + ca.bilin(self.P_term, E[:, self.N], E[:, self.N])


class PitchLineZW(LineMixin, BaselineZeroWindOptimized, PitchMPCBase):
    """Follows the start-to-goal line at the still-air best-range speed V_C, ignoring the wind."""
    name = "Baseline_line_zero_wind_pitch"

    def __init__(self, *a, **kw):
        kw.setdefault("R", R_SMOOTH)
        super().__init__(*a, **kw)


class PitchLineWO(LineMixin, BaselineWindOptimized, PitchMPCBase):
    """Follows the start-to-goal line at the speed to fly for the wind measured over the last 5 s."""
    name = "Baseline_line_wind_optimized_pitch"

    def __init__(self, *a, **kw):
        kw.setdefault("R", R_SMOOTH)
        super().__init__(*a, **kw)


# ------------------------------------------------------------------ simulated plane
class PitchSimulator(Simulator):
    """The plane on the 5-state model, no lag. run() takes a 5-state s0 and logs the usual layout."""

    def __init__(self, forecast, errors=None, dt_sub=0.02):
        super().__init__(forecast, errors, dt_sub, lag=None)
        self.rhs5 = make_rhs5(forecast, "plant5")

    def _eval5(self, s, u, t, seg):
        e, ed = self.errors.at(t, seg)
        sdot, Pb, w, _ = self.rhs5(s, u, e, ed)
        return np.array(sdot).ravel(), float(Pb), np.array(w).ravel(), e

    def _make_step(self, n_sub, h):
        """One CasADi call for a whole control step: n_sub RK4 substeps with the input held.
        The errors are linear in time within one error-grid segment (the control step and the error
        grid share dt = 0.5 s), so they enter as q(tau) = q0 + qdot * tau, tau = time into the step.
        Returns every substep's state, battery power, wind and errors at its end, and the energy."""
        s0, u = ca.SX.sym("s0", 5), ca.SX.sym("u", 2)
        q0, qd = ca.SX.sym("q0", 4), ca.SX.sym("qd", 4)
        rhs = lambda x, tau: self.rhs5(x, u, q0 + qd * tau, qd)       # noqa: E731
        x, E, S, PB, W, Qs, Es = s0, 0, [], [], [], [], []
        for i in range(n_sub):
            tau = i * h
            k1, p1, _, _ = rhs(x, tau)
            k2, p2, _, _ = rhs(x + h / 2 * k1, tau + h / 2)
            k3, p3, _, _ = rhs(x + h / 2 * k2, tau + h / 2)
            k4, p4, _, _ = rhs(x + h * k3, tau + h)
            x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            E = E + h / 6 * (p1 + 2 * p2 + 2 * p3 + p4)
            _, pb, w, _ = rhs(x, tau + h)
            S.append(x), PB.append(pb), W.append(w), Qs.append(q0 + qd * (tau + h)), Es.append(E)
        return ca.Function("plant_step", [s0, u, q0, qd],
                           [ca.horzcat(*S), ca.horzcat(*PB), ca.horzcat(*W), ca.horzcat(*Qs), ca.horzcat(*Es)])

    def run(self, policy, s0, goal, u0=None, t_end=900.0, dt_ctrl=P.DT, r_goal=P.R_G):
        """Same flight as run_loop (the original substep-by-substep loop), one CasADi call per step."""
        if t_end > self.errors.t_end:
            raise ValueError("t_end is longer than the sampled errors")
        n_sub, h = int(round(dt_ctrl / self.dt_sub)), self.dt_sub
        if abs(dt_ctrl - self.errors.dt) > 1e-12:
            return self.run_loop(policy, s0, goal, u0, t_end, dt_ctrl, r_goal)
        step = self._make_step(n_sub, h)
        s, t, E = np.array(s0, float), 0.0, 0.0
        act = lambda s, d: np.array([d, s[4] - s[3]])          # noqa: E731  [delta_t, alpha]
        d_t = np.nan if u0 is None else float(u0[0])
        _, _, w, e = self._eval5(s, np.zeros(2), t, None)
        rows = [(t, s[:4], np.full(2, np.nan), act(s, d_t), w, e, np.nan, E)]
        end = "t_end"
        while t < t_end - 1e-9 and end == "t_end":
            if hasattr(policy, "measure"):
                policy.measure(t, s.copy(), np.array(w, float))
            u = np.asarray(policy(t, s.copy()), float).ravel()
            q0, qd = self.errors.at(t, self.errors.segment(t))
            S, PB, W, Q, Ec = (np.array(m) for m in step(s, u, q0, qd))
            for i in range(n_sub):
                s, t = S[:, i], t + h
                Pb, w, e = float(PB[0, i]), W[:, i], Q[:, i]
                rows.append((t, s[:4].copy(), u, act(s, u[0]), w, e, Pb, E + float(Ec[0, i])))
                if np.hypot(s[0] - goal[0], s[1] - goal[1]) <= r_goal:
                    end = "goal"
                elif not np.all(np.isfinite(s)):
                    end = "stopped: state is NaN"
                elif s[1] <= 0.0:
                    end = "stopped: hit the ground"
                elif s[2] <= 0.5 * P.V_MIN:
                    end = "stopped: airspeed below half of V_min"
                elif s[0] > goal[0] + r_goal:          # the plane can't turn back in this 2D model
                    end = "stopped: passed the goal"
                if end != "t_end":
                    break
            E = rows[-1][-1]
        cols = list(zip(*rows))
        return Log(*(np.array(c) for c in cols), goal=tuple(goal), end=end)

    def run_loop(self, policy, s0, goal, u0=None, t_end=900.0, dt_ctrl=P.DT, r_goal=P.R_G):
        if t_end > self.errors.t_end:
            raise ValueError("t_end is longer than the sampled errors")
        n_sub, h = int(round(dt_ctrl / self.dt_sub)), self.dt_sub
        s, t, E = np.array(s0, float), 0.0, 0.0
        act = lambda s, d: np.array([d, s[4] - s[3]])          # noqa: E731  [delta_t, alpha]
        d_t = np.nan if u0 is None else float(u0[0])
        _, _, w, e = self._eval5(s, np.zeros(2), t, None)
        rows = [(t, s[:4], np.full(2, np.nan), act(s, d_t), w, e, np.nan, E)]
        end = "t_end"
        while t < t_end - 1e-9 and end == "t_end":
            if hasattr(policy, "measure"):
                policy.measure(t, s.copy(), np.array(w, float))
            u = np.asarray(policy(t, s.copy()), float).ravel()
            for _ in range(n_sub):
                seg = self.errors.segment(t)
                k1, p1, _, _ = self._eval5(s, u, t, seg)
                k2, p2, _, _ = self._eval5(s + h / 2 * k1, u, t + h / 2, seg)
                k3, p3, _, _ = self._eval5(s + h / 2 * k2, u, t + h / 2, seg)
                k4, p4, _, _ = self._eval5(s + h * k3, u, t + h, seg)
                s = s + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
                t, E = t + h, E + h / 6 * (p1 + 2 * p2 + 2 * p3 + p4)
                _, Pb, w, e = self._eval5(s, u, t, self.errors.segment(t - 1e-9))
                rows.append((t, s[:4].copy(), u, act(s, u[0]), w, e, Pb, E))
                if np.hypot(s[0] - goal[0], s[1] - goal[1]) <= r_goal:
                    end = "goal"
                elif not np.all(np.isfinite(s)):
                    end = "stopped: state is NaN"
                elif s[1] <= 0.0:
                    end = "stopped: hit the ground"
                elif s[2] <= 0.5 * P.V_MIN:
                    end = "stopped: airspeed below half of V_min"
                elif s[0] > goal[0] + r_goal:          # the plane can't turn back in this 2D model
                    end = "stopped: passed the goal"
                if end != "t_end":
                    break
        cols = list(zip(*rows))
        return Log(*(np.array(c) for c in cols), goal=tuple(goal), end=end)
