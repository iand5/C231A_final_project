"""
Baseline MPCs (docs/model_and_mpc.md, "Baseline MPCs"): track level flight at the goal altitude and an
airspeed reference, and ignore the battery. Three versions differ only in the speed reference:

    Baseline_zero_wind_optimized      the still-air best-range speed V_C, whatever the wind (a simple
                                      autopilot)
    Baseline_wind_optimized           the best-range speed for the wind MEASURED at the plane, averaged
                                      over the last few control samples (long enough to smooth noise,
                                      short enough to follow a change in the wind), held constant over
                                      the horizon; no forecast
    Baseline_forecast_wind_optimized  the best-range speed for the FORECAST wind along the predicted
                                      path (not in the default runs)

    J_T = sum_{k=1}^{N-1} e_k' Q e_k  +  e_N' P e_N  +  J_smooth,     e_k = [z_k - z_G, V_k - V_ref,k, gamma_k]

The wind-aware references use the "speed to fly" (energy_mpc.model.speed_to_fly): faster into a
headwind or sinking air, slower in a tailwind or rising air, as a competent pilot would fly.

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


# Measured wind is averaged over this many control samples (10 x 0.5 s = 5 s).
WIND_WINDOW = 10
SPEED_REFS = ("still_air", "measured", "forecast")


class BaselineMPC(MPCBase):
    name = "baseline"

    def __init__(self, forecast, goal, u_prev, Q=Q_TRACK, speed_ref="measured", window=WIND_WINDOW, **kw):
        """speed_ref: 'still_air' (V_C everywhere), 'measured' (speed to fly for the average of the
        last `window` wind measurements) or 'forecast' (speed to fly for the forecast wind along the
        predicted path)."""
        if speed_ref not in SPEED_REFS:
            raise ValueError(f"speed_ref must be one of {SPEED_REFS}")
        self.Q = np.asarray(Q, float)
        self.P_term = lqr_terminal_weight(self.Q, kw.get("R", R_SMOOTH), kw.get("dt", P.DT))
        self.speed_ref, self.window = speed_ref, int(window)
        self._w_meas = []
        super().__init__(forecast, goal, u_prev, **kw)
        self._wind_map = forecast.function().map(self.N + 1)

    def measure(self, t, s, w):
        """Wind measured at the plane (ground velocity minus air velocity), called by the simulator
        just before each control step."""
        self._w_meas.append(np.asarray(w, float))
        del self._w_meas[:-self.window]

    def _cost(self):
        self.p_vref = self.opti.parameter(1, self.N + 1)
        S = self.S
        E = ca.vertcat(S[1, :] - self.goal[1], S[2, :] - self.p_vref, S[3, :])
        J = 0
        for k in range(1, self.N):
            J += ca.bilin(self.Q, E[:, k], E[:, k])
        return J + ca.bilin(self.P_term, E[:, self.N], E[:, self.N])

    def speed_reference(self, S_guess):
        """Airspeed reference at each step of the horizon."""
        if self.speed_ref == "still_air":
            return np.full(self.N + 1, P.V_C)
        if self.speed_ref == "measured":
            wx, wz = np.mean(self._w_meas, axis=0) if self._w_meas else (0.0, 0.0)
            w = np.array([np.full(self.N + 1, wx), np.full(self.N + 1, wz)])
        else:
            w = np.array(self._wind_map(S_guess[0:1, :], S_guess[1:2, :])[0])
        return np.maximum(best_speed(w[0], w[1]), P.V_MIN + V_REF_MARGIN)

    def _before_solve(self, t, s):
        S_guess, _ = self._initial_guess(s)
        self._vref = self.speed_reference(S_guess)
        self.opti.set_value(self.p_vref, self._vref[None, :])

    def _after_solve(self, sol, row):
        row["V_ref"] = float(self._vref[0])


class BaselineZeroWindOptimized(BaselineMPC):
    """Holds the still-air best-range speed V_C and the goal altitude, ignoring the wind."""
    name = "Baseline_zero_wind_optimized"

    def __init__(self, forecast, goal, u_prev, **kw):
        super().__init__(forecast, goal, u_prev, speed_ref="still_air", **kw)


class BaselineWindOptimized(BaselineMPC):
    """Flies the speed to fly for the wind measured over the last few samples (no forecast)."""
    name = "Baseline_wind_optimized"

    def __init__(self, forecast, goal, u_prev, **kw):
        super().__init__(forecast, goal, u_prev, speed_ref="measured", **kw)


class BaselineForecastWindOptimized(BaselineMPC):
    """Flies the speed to fly for the forecast wind along the predicted path."""
    name = "Baseline_forecast_wind_optimized"

    def __init__(self, forecast, goal, u_prev, **kw):
        super().__init__(forecast, goal, u_prev, speed_ref="forecast", **kw)
