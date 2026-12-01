"""
Baseline MPC (docs/model_and_mpc.md, "Baseline MPC"): track level flight at the goal altitude and the
best-range airspeed for the forecast wind, and ignore the battery.

    J_T = sum_{k=1}^{N-1} e_k' Q e_k  +  e_N' P e_N  +  J_smooth,     e_k = [z_k - z_G, V_k - V_ref,k, gamma_k]

The speed reference is the "speed to fly" for the forecast wind along the predicted path
(energy_mpc.model.speed_to_fly): faster into a headwind or sinking air, slower in a tailwind or
rising air. This is what a competent pilot or autopilot would do, so the baseline is a fair
opponent: the energy MPC must win by things tracking cannot do (using rising air, trading speed for
height, planning ahead), not by knowing to fly faster into a headwind.

P is the LQR (linear quadratic regulator) cost-to-go for [z, V, gamma] on the still-air model
linearized at cruise. x has no weight, so the plane moves forward freely.
"""
import casadi as ca
import numpy as np
from scipy.linalg import solve_discrete_are

from ..model import params as P
from ..model.dynamics import make_rk4_step
from ..model.speed_to_fly import best_speed
from ..model.trim import trim_state
from ..wind import WindField
from .common import MPCBase, R_SMOOTH

# Tracking weights on [z - z_G, V - V_ref, gamma], in joules per unit error^2 (same units as J_smooth).
# Tuned 2026-12-01 for the lowest fair energy over the rising-air, mixed and goal-altitude cases
# with forecast errors and lag (a light altitude weight lets it keep height gained in rising air).
Q_TRACK = np.diag([0.2, 50.0, 2000.0])
# The speed reference stays this far above V_min: tracking a speed that sits exactly on the
# minimum-speed limit (the speed to fly in rising air) makes the controller chatter against it.
V_REF_MARGIN = 0.5


def lqr_terminal_weight(Q=Q_TRACK, R=R_SMOOTH, dt=P.DT):
    """P from the discrete Riccati equation for [z, V, gamma] at still-air cruise."""
    F = make_rk4_step(WindField(), dt)
    s, u = ca.SX.sym("s", 4), ca.SX.sym("u", 2)
    jac = ca.Function("linearize", [s, u], [ca.jacobian(F(s, u), s), ca.jacobian(F(s, u), u)])
    s0, u0 = trim_state(P.V_C)
    A, B = (np.array(m) for m in jac(s0, u0))
    idx = [1, 2, 3]                                       # drop x: it is not weighted
    return solve_discrete_are(A[np.ix_(idx, idx)], B[idx, :], Q, np.diag(R))


class BaselineMPC(MPCBase):
    name = "baseline"

    def __init__(self, forecast, goal, u_prev, Q=Q_TRACK, wind_speed_ref=True, **kw):
        """wind_speed_ref=False tracks the still-air cruise speed V_C everywhere (the naive version)."""
        self.Q = np.asarray(Q, float)
        self.P_term = lqr_terminal_weight(self.Q, kw.get("R", R_SMOOTH), kw.get("dt", P.DT))
        self.wind_speed_ref = wind_speed_ref
        super().__init__(forecast, goal, u_prev, **kw)
        self._wind_map = forecast.function().map(self.N + 1)

    def _cost(self):
        self.p_vref = self.opti.parameter(1, self.N + 1)
        S = self.S
        E = ca.vertcat(S[1, :] - self.goal[1], S[2, :] - self.p_vref, S[3, :])
        J = 0
        for k in range(1, self.N):
            J += ca.bilin(self.Q, E[:, k], E[:, k])
        return J + ca.bilin(self.P_term, E[:, self.N], E[:, self.N])

    def speed_reference(self, S_guess):
        """Best-range airspeed for the forecast wind at each predicted position."""
        if not self.wind_speed_ref:
            return np.full(self.N + 1, P.V_C)
        w = np.array(self._wind_map(S_guess[0:1, :], S_guess[1:2, :])[0])
        return np.maximum(best_speed(w[0], w[1]), P.V_MIN + V_REF_MARGIN)

    def _before_solve(self, t, s):
        S_guess, _ = self._initial_guess(s)
        self._vref = self.speed_reference(S_guess)
        self.opti.set_value(self.p_vref, self._vref[None, :])

    def _after_solve(self, sol, row):
        row["V_ref"] = float(self._vref[0])
