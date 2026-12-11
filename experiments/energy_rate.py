"""
Two controllers on the pitch-rate model (experiments/pitch_rate.py):

PitchEnergyVG  picks BOTH the airspeed and the flight-path angle from the energy per meter

        e(V, gamma) = ( P_b(V, gamma) - m g (V sin(gamma) + w_z) / eta ) / ( V cos(gamma) + w_x )

    P_b(V, gamma)  battery power for steady flight at airspeed V and air-relative path angle gamma
                   (tabulated once from the still-air trim; steady flight in a uniform wind is the same)
    (w_x, w_z)     wind measured at the plane, averaged over the last 5 s (as the WO baseline)
    eta            moving average over the last ETA_WINDOW = 30 s of the matched eta* for each measured
                   wind (experiments/custom/eta.py: the marginal battery -> mechanical efficiency at the
                   speed to fly for that wind)
    (V*, gamma*)   argmin of e over the table; points that need throttle outside [0, 1], alpha outside
                   its range or a ground speed below 0.5 m/s are left out. Among points within E_TOL of
                   the minimum the smallest |gamma| is taken (in still air e is almost flat in gamma).
    The MPC then tracks [V - V*, gamma - gamma*] with the baseline weights (50, 2000) and J_smooth. It
    has no altitude target: the altitude limits and the goal cone (soft constraints) bring it home.

PitchLineWX    the line baseline (straight start-to-goal line, level here) at the best airspeed for the
               HORIZONTAL wind only: best_speed(w_x, 0). Vertical wind is ignored.

Nothing in flightlab/ is changed.
"""
import os
from functools import lru_cache
from pathlib import Path

import casadi as ca
import numpy as np
from scipy.linalg import solve_discrete_are

from flightlab.model import params as P
from flightlab.model.dynamics import battery_power_np, make_rk4_step
from flightlab.model.speed_to_fly import best_speed
from flightlab.model.trim import trim, trim_state
from flightlab.mpc.baseline import V_REF_MARGIN, BaselineWindOptimized
from flightlab.mpc.common import R_SMOOTH, smooth_pos
from flightlab.wind import WindField
from experiments.custom.eta import matched_eta
from experiments.pitch_rate import LineMixin, PitchLineZW, PitchMPCBase

VS = np.arange(P.V_MIN + V_REF_MARGIN, 22.0001, 0.1)          # airspeeds searched [m/s]
GS = np.deg2rad(np.arange(-15.0, 15.001, 0.25))                # path angles searched [rad]
ETA_WINDOW = 60                                                # 60 x 0.5 s = 30 s
E_TOL = 0.005                                                  # tie tolerance on e [J/m]
Q_VG = np.diag([50.0, 2000.0])                                 # weights on [V - V*, gamma - gamma*]
# Energy MPC smoothing: R_SMOOTH with 4x the alpha weight (Bryson: 0.2 deg of alpha per step instead of
# 0.4). With 1x it bounced along the goal-cone edge (gamma swinging -3..-12 deg every 2 s, 23 cone
# contacts in rising air); 4x removes that at no energy cost, 16x and up react too slowly to gusts.
R_ENERGY = R_SMOOTH * np.array([1.0, 4.0])


CACHE = Path(__file__).resolve().parents[1] / "results" / "cache" / "power_table.npz"


@lru_cache(maxsize=None)
def power_table():
    """P_b on the (VS, GS) grid; NaN where steady flight needs throttle or alpha out of range.
    Saved to results/cache/power_table.npz the first time (about 10 s), then loaded."""
    if CACHE.exists():
        d = np.load(CACHE)
        if d["VS"].shape == VS.shape and np.allclose(d["VS"], VS) and d["GS"].shape == GS.shape \
                and np.allclose(d["GS"], GS):
            return d["Pb"]
    Pb = _power_table()
    CACHE.parent.mkdir(parents=True, exist_ok=True)
    tmp = CACHE.with_name(f"power_table_{os.getpid()}.npz")
    np.savez(tmp, VS=VS, GS=GS, Pb=Pb)
    os.replace(tmp, CACHE)
    return Pb


def _power_table():
    Pb = np.full((len(VS), len(GS)), np.nan)
    for i, V in enumerate(VS):
        guess = (0.05, 0.2)
        for j, g in enumerate(GS):
            a, dt, ok = trim(V, gamma=g, guess=guess, full_output=True)
            if ok:
                guess = (a, dt)
                if 0.0 <= dt <= 1.0 and P.ALPHA_MIN <= a <= P.ALPHA_MAX:
                    Pb[i, j] = battery_power_np(V, dt)
    return Pb


def energy_map(wx, wz, eta):
    """e(V, gamma) on the grid [J/m]; inf where not flyable."""
    Pb = power_table()
    V, G = VS[:, None], GS[None, :]
    num = Pb - P.M * P.G * (V * np.sin(G) + wz) / eta
    den = V * np.cos(G) + wx
    return np.where(np.isfinite(Pb) & (den > 0.5), num / np.maximum(den, 0.5), np.inf)


def best_v_gamma(wx, wz, eta, slope=None, tol=E_TOL):
    """(V*, gamma*, e*) for one wind and eta. Ties (within E_TOL of the minimum) go to the smallest
    |gamma|, or, when `slope` is given, to the ground-path slope dz/dx closest to it.

    The tie is broken over gamma only: each gamma keeps its own best speed V*(gamma) = argmin_V e, the
    gammas whose best e is within tol of the minimum are the candidates, and the tie picks one of them.
    (Breaking the tie over every (V, gamma) cell let V jump by up to 1.4 m/s between steps: many
    (V, gamma) pairs give the same ground slope, and a tiny wind change flipped between them.)"""
    e = energy_map(wx, wz, eta)
    iv = np.argmin(e, axis=0)                          # best speed index for each gamma
    cols = np.arange(e.shape[1])
    e_g, V_g = e[iv, cols], VS[iv]
    near = e_g <= e_g.min() + tol
    if slope is None:
        tie = np.abs(GS)
    else:
        ground = (V_g * np.sin(GS) + wz) / np.maximum(V_g * np.cos(GS) + wx, 0.5)
        tie = np.abs(ground - slope)
    j = int(np.argmin(np.where(near, tie + 1e-6 * e_g, np.inf)))
    return float(V_g[j]), float(GS[j]), float(e_g[j])


def lqr_vg(Q=Q_VG, R=R_SMOOTH, dt=P.DT):
    """End weight for [V, gamma] from the Riccati equation on the alpha-input model at cruise."""
    F = make_rk4_step(WindField(), dt)
    s, u = ca.SX.sym("s", 4), ca.SX.sym("u", 2)
    jac = ca.Function("lin", [s, u], [ca.jacobian(F(s, u), s), ca.jacobian(F(s, u), u)])
    A, B = (np.array(m) for m in jac(*trim_state(P.V_C)))
    idx = [2, 3]
    return solve_discrete_are(A[np.ix_(idx, idx)], B[idx, :], Q, np.diag(R))


class PitchEnergyVG(BaselineWindOptimized, PitchMPCBase):
    """Tracks (V*, gamma*) = argmin e(V, gamma) for the measured wind and the moving-average eta."""
    name = "energy_V_gamma_pitch"

    def __init__(self, forecast, goal, u_prev, eta_window=ETA_WINDOW, e_tol=E_TOL, Q_e=None,
                 p_scale=1.0, **kw):
        """Knobs: eta_window (samples), e_tol (tie band, J/m), Q_e (2x2 or 2 diagonal weights),
        p_scale (multiplies the Riccati end weight), and through **kw: window (wind-average
        samples) and R (smoothing weights [r_t, r_alpha])."""
        kw.setdefault("R", R_ENERGY)
        self.eta_window, self._eta_hist = int(eta_window), []
        self.e_tol = float(e_tol)
        Q_e = Q_VG if Q_e is None else np.asarray(Q_e, float)
        self.Q_e = np.diag(Q_e) if Q_e.ndim == 1 else Q_e
        self.P_vg = float(p_scale) * lqr_vg(self.Q_e, np.asarray(kw["R"], float))
        super().__init__(forecast, goal, u_prev, **kw)
        power_table()

    def measure(self, t, s, w):
        super().measure(t, s, w)
        self._eta_hist.append(float(matched_eta(w[0], w[1])))
        del self._eta_hist[:-self.eta_window]

    def _cost(self):
        self.p_vref, self.p_gref = self.opti.parameter(), self.opti.parameter()
        S = self.S
        E = ca.vertcat(S[2, :] - self.p_vref, S[3, :] - self.p_gref)
        J = 0
        for k in range(1, self.N):
            J += ca.bilin(self.Q_e, E[:, k], E[:, k])
        return J + ca.bilin(self.P_vg, E[:, self.N], E[:, self.N])

    def _tie_slope(self, s):
        return None

    def _before_solve(self, t, s):
        wx, wz = np.mean(self._w_meas, axis=0) if self._w_meas else (0.0, 0.0)
        self._eta = float(np.mean(self._eta_hist)) if self._eta_hist else P.ETA_REF
        self._V, self._g, self._e = best_v_gamma(wx, wz, self._eta, self._tie_slope(s), self.e_tol)
        self.opti.set_value(self.p_vref, self._V)
        self.opti.set_value(self.p_gref, self._g)

    def _after_solve(self, sol, row):
        row.update(V_ref=self._V, gamma_ref=self._g, e_star=self._e, eta_ref=self._eta)


GOAL_SLOPE_MIN_DIST = 50.0      # [m] the goal slope uses at least this much distance to go


class PitchEnergyVGGoal(PitchEnergyVG):
    """PitchEnergyVG with ties broken toward the ground slope that points at the goal from the plane:
    dz/dx = (z_G - z) / (x_G - x). Where e is flat (still air, horizontal wind) it spreads a climb or
    descent over the trip instead of leaving it to the goal cone."""
    name = "energy_V_gamma_goal_tie_pitch"

    def _tie_slope(self, s):
        return (self.goal[1] - s[1]) / max(self.goal[0] - s[0], GOAL_SLOPE_MIN_DIST)


Q_Z_PULL = 0.2      # weight on (z - z_line)^2, the baseline's altitude weight [J/m^2]


class PitchEnergyVGPull(PitchEnergyVGGoal):
    """PitchEnergyVGGoal plus a light pull toward the straight start-to-goal line:
        J += sum_{k=1}^{N} Q_Z_PULL (z_k - z_line(x_k))^2
    so height that will have to be lost (or gained) later costs something now."""
    name = "energy_V_gamma_pull_pitch"

    def __init__(self, forecast, goal, u_prev, start=(0.0, 100.0), q_z=Q_Z_PULL, **kw):
        self.start, self.q_z = (float(start[0]), float(start[1])), float(q_z)
        super().__init__(forecast, goal, u_prev, **kw)

    def _cost(self):
        J = super()._cost()
        (x0, z0), (xG, zG) = self.start, self.goal
        slope = (zG - z0) / (xG - x0)
        dz = self.S[1, 1:] - (z0 + (self.S[0, 1:] - x0) * slope)
        return J + self.q_z * ca.sumsqr(dz)


FUNNEL_SLOPE = 0.03   # outer funnel half-width grows 3 cm per meter to go (goal cone: 10 cm) [-]
Q_FUNNEL = 2.0        # weight on the squared distance outside the funnel [J/m^2]
# Arrival: near the goal both tuned controllers are pulled (softly) toward level flight at the still-air
# best-range speed V_C, the state every flight starts in, so they usually end with the same stored
# energy. It is a pull, not a requirement: with no airbrakes the X8 can't hold altitude at V_C in lift
# stronger than its ~1 m/s glide sink, so reaching the goal altitude always comes first (Q_CENTER is
# the largest weight). Same fixed weights for both controllers.
Q_CENTER = 50.0       # weight on (z - z_G)^2 for predicted points near the goal [J/m^2]
CENTER_LEN = 15.0     # [m] the altitude weight fades as exp(-((x_G - x)/CENTER_LEN)^2)
# "Level" means level over the ground (altitude not changing), not gamma = 0: gamma is relative to
# the air, and holding altitude in sinking air takes a positive gamma. Stored energy only depends on
# altitude and airspeed.
Q_ARR_V = 20.0        # weight on (V - V_C)^2 near the goal
Q_ARR_ZD = 20.0       # weight on the vertical speed over the ground dz/dt near the goal [1/(m/s)^2]
ARRIVE_LEN = 40.0     # [m] the speed and dz/dt weights fade as exp(-((x_G - x)/ARRIVE_LEN)^2)
ARRIVE_DV = 0.5       # arrival_ok (reported, not required): within this of V_C [m/s] ...
ARRIVE_DZ = 0.3       # ... with |dz/dt| at most this over the last 0.5 s [m/s]


def arrival_cost(mpc):
    """Pull the predicted states near the goal to z_G, V_C and level flight over the ground."""
    x, z, V = mpc.S[0, 1:], mpc.S[1, 1:], mpc.S[2, 1:]
    zd = (mpc.S[1, 1:] - mpc.S[1, :-1]) / mpc.dt               # vertical speed over the ground
    xG, zG = mpc.goal
    near_z = ca.exp(-((xG - x) / CENTER_LEN) ** 2)
    near = ca.exp(-((xG - x) / ARRIVE_LEN) ** 2)
    return ca.sum2(Q_CENTER * near_z * (z - zG) ** 2
                   + near * (Q_ARR_V * (V - P.V_C) ** 2 + Q_ARR_ZD * zd ** 2))


def arrival_ok(log):
    """True when the flight reached the goal within ARRIVE_DV of V_C and level over the ground."""
    return bool(log.reached and abs(float(log.s[-1, 2]) - P.V_C) <= ARRIVE_DV
                and abs(end_climb_rate(log)) <= ARRIVE_DZ)


def end_climb_rate(log, span=0.5):
    """Vertical speed over the ground over the last `span` seconds [m/s]."""
    i = max(0, int(np.searchsorted(log.t, log.t[-1] - span)) - 1)
    return float((log.s[-1, 1] - log.s[i, 1]) / max(log.t[-1] - log.t[i], 1e-9))


class PitchEnergyVGFunnel(PitchEnergyVGGoal):
    """PitchEnergyVGGoal plus a soft outer funnel around the goal altitude, wider-reaching than the
    goal cone. Inside the funnel altitude is free; outside it costs Q_FUNNEL per m^2 per step:
        w(x)  = r_G/2 + FUNNEL_SLOPE * max(x_G - x, 0)
        J    += sum_{k=1}^{N} Q_FUNNEL * ( max(z_k - z_G - w, 0)^2 + max(z_G - z_k - w, 0)^2 )
    The funnel narrows as the plane gets closer, so the pull toward z_G grows with progress.
    At the start (1500 m to go) it is +-45.5 m wide; at 500 m to go, +-15.5 m.
    Plus the arrival cost (arrival_cost): near the goal the plan is pulled to z_G, V_C and level flight."""
    name = "energy_V_gamma_funnel_pitch"

    def __init__(self, *a, slope=FUNNEL_SLOPE, q_f=Q_FUNNEL, **kw):
        self.f_slope, self.q_f = float(slope), float(q_f)
        super().__init__(*a, **kw)

    def _cost(self):
        J = super()._cost()
        x, z, zG = self.S[0, 1:], self.S[1, 1:], self.goal[1]
        w = P.R_G / 2 + self.f_slope * smooth_pos(self.goal[0] - x)
        out_hi = smooth_pos(z - zG - w, 0.1)
        out_lo = smooth_pos(zG - z - w, 0.1)
        return J + self.q_f * (ca.sumsqr(out_hi) + ca.sumsqr(out_lo)) + arrival_cost(self)


class PitchLineWX(LineMixin, BaselineWindOptimized, PitchMPCBase):
    """Follows the start-to-goal line at the best airspeed for the measured horizontal wind only, with
    the same arrival cost as PitchEnergyVGFunnel (level, at V_C, at z_G)."""
    name = "Baseline_line_horizontal_wind_pitch"

    def __init__(self, *a, **kw):
        kw.setdefault("R", R_SMOOTH)
        super().__init__(*a, **kw)

    def _cost(self):
        return super()._cost() + arrival_cost(self)

    def speed_reference(self, S_guess):
        wx = np.mean(self._w_meas, axis=0)[0] if self._w_meas else 0.0
        return np.full(self.N + 1, max(float(best_speed(wx, 0.0)), P.V_MIN + V_REF_MARGIN))


LINE_BAND = 0.5                                # [m] strict line: allowed altitude error before the slack
Q_STRICT = np.diag([2000.0, 50.0, 2000.0])     # [z - z_line, V - V_C, gamma - gamma_line]


class PitchLineZWArrive(PitchLineZW):
    """Simplest baseline: flies the straight start-to-goal line itself at the still-air best-range speed
    V_C, ignoring the wind. Altitude is held to the line: a large altitude weight (Q_STRICT) plus a soft
    band |z - z_line| <= LINE_BAND with the same slack penalty as the limits, so it gives up speed before
    it leaves the line. Same arrival cost as the other tuned-set controllers."""
    name = "Baseline_strict_line_zero_wind_pitch"

    def __init__(self, *a, slack_weight=1e4, **kw):
        kw.setdefault("Q", Q_STRICT)
        self._band_weight = float(slack_weight)
        super().__init__(*a, slack_weight=slack_weight, **kw)

    def _extra_constraints(self):
        (x0, z0), (xG, zG) = self.start, self.goal
        x, z = self.S[0, 1:], self.S[1, 1:]
        dz = z - (z0 + (x - x0) * (zG - z0) / (xG - x0))
        self.band_slack = self.opti.variable(1, self.N)
        self.opti.subject_to(self.band_slack >= 0)
        self.opti.subject_to(dz - LINE_BAND <= self.band_slack)
        self.opti.subject_to(-dz - LINE_BAND <= self.band_slack)

    def _cost(self):
        J_band = self._band_weight * (ca.sum2(self.band_slack) + ca.sumsqr(self.band_slack))
        return super()._cost() + arrival_cost(self) + J_band
