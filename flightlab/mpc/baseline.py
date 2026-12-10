"""
Baseline MPCs (docs/model_and_mpc.md, "Baseline MPCs"): track a path and an airspeed reference, and
ignore the battery. Three versions differ in the speed reference, and the first also in the path:

    Baseline_zero_wind_optimized      the still-air best-range speed V_C, whatever the wind, along the
                                      straight line from start to goal, also when they are at
                                      different altitudes (a simple autopilot)
    Baseline_wind_optimized           the best-range speed for the wind MEASURED at the plane, averaged
                                      over the last few control samples (long enough to smooth noise,
                                      short enough to follow a change in the wind), held constant over
                                      the horizon; no forecast
    Baseline_forecast_wind_optimized  the best-range speed for the FORECAST wind along the predicted
                                      path (not in the default runs)

    J_T = sum_{k=1}^{N-1} e_k' Q e_k  +  e_N' P e_N  +  J_smooth,     e_k = [z_k - z_G, V_k - V_ref,k, gamma_k]

The wind-optimized baselines hold level flight at the goal altitude (e_k above). The zero-wind
baseline follows the line instead (path="line"):
    e_k = [z_k - z_line(x_k), V_k - V_C, gamma_k - gamma_line],
    z_line(x) = z_0 + slope (x - x_0),   slope = (z_G - z_0) / (x_G - x_0),   gamma_line = atan(slope)

The wind-aware references use the "speed to fly" (flightlab.model.speed_to_fly): faster into a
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
# Weights for path="line" (the zero-wind baseline): the altitude error is now the distance from the
# straight start-goal line, which the plane must stay on, so it is weighted more. Tuned 2026-12-09:
# an altitude weight of 2 keeps the plane within 0.3 m of the line for a goal 50 m higher or lower.
# The flight-path-angle weight is the damping of the altitude error (its rate is V times the angle
# error). With 2000 the plane oscillates (flight-path angle beyond +-40 deg) in 3 m/s rising air,
# where the motor is off and it cannot hold both the line and the speed; with 8000 it does not.
Q_LINE = np.diag([2.0, 50.0, 8000.0])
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
PATHS = ("level", "line")


class BaselineMPC(MPCBase):
    name = "baseline"

    def __init__(self, forecast, goal, u_prev, Q=None, speed_ref="measured", window=WIND_WINDOW,
                 path="level", **kw):
        """speed_ref: 'still_air' (V_C everywhere), 'measured' (speed to fly for the average of the
        last `window` wind measurements) or 'forecast' (speed to fly for the forecast wind along the
        predicted path).
        path: 'level' (hold the goal altitude) or 'line' (follow the straight line from the point
        where the controller is first called to the goal point, also when they differ in altitude).
        Q: tracking weights; None = Q_TRACK for 'level', Q_LINE for 'line'."""
        if speed_ref not in SPEED_REFS:
            raise ValueError(f"speed_ref must be one of {SPEED_REFS}")
        if path not in PATHS:
            raise ValueError(f"path must be one of {PATHS}")
        self.path, self.start = path, None
        self.Q = np.asarray((Q_LINE if path == "line" else Q_TRACK) if Q is None else Q, float)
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
        if self.path == "line":
            # p_line = [x_0, z_0, slope]: altitude error from the line, flight-path angle error from
            # the line's angle (the still-air value; the wind is not used).
            self.p_line = self.opti.parameter(3)
            x0, z0, slope = self.p_line[0], self.p_line[1], self.p_line[2]
            E = ca.vertcat(S[1, :] - (z0 + slope * (S[0, :] - x0)), S[2, :] - self.p_vref,
                           S[3, :] - ca.atan(slope))
        else:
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

    def line_altitude(self, x):
        """Altitude of the reference line at x (path='line', after the first call)."""
        x0, z0, slope = self._line
        return z0 + slope * (np.asarray(x, float) - x0)

    def _before_solve(self, t, s):
        if self.path == "line":
            if self.start is None:                       # the line starts where the flight starts
                self.start = (float(s[0]), float(s[1]))
                run = max(self.goal[0] - self.start[0], 1.0)
                self._line = (*self.start, (self.goal[1] - self.start[1]) / run)
            self.opti.set_value(self.p_line, self._line)
        S_guess, _ = self._initial_guess(s)
        self._vref = self.speed_reference(S_guess)
        self.opti.set_value(self.p_vref, self._vref[None, :])

    def _after_solve(self, sol, row):
        row["V_ref"] = float(self._vref[0])
        if self.path == "line":
            row["z_ref"] = float(self.line_altitude(self.plan_S[0, 0]))


class BaselineZeroWindOptimized(BaselineMPC):
    """Holds the still-air best-range speed V_C along the straight line from start to goal,
    ignoring the wind."""
    name = "Baseline_zero_wind_optimized"

    def __init__(self, forecast, goal, u_prev, path="line", **kw):
        super().__init__(forecast, goal, u_prev, speed_ref="still_air", path=path, **kw)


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
