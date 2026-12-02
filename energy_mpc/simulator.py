"""
The simulated plane: flies the X8 model through the TRUE wind (forecast plus errors).

Each controller step (0.5 s) the commanded input is held constant and the state is advanced with fine
fixed RK4 substeps (default 0.02 s). Battery energy is integrated with the same RK4 weights. The run
stops when the plane is within r_goal of the goal, leaves the safe envelope, or reaches t_end.

Actuator lag (the MPC model has none): the actual throttle and angle of attack follow the commands
with first-order lags, u_act' = (u_cmd - u_act) / tau, tau = (TAU_T, TAU_ALPHA) by default. This
stands in for the motor response and the pitch dynamics the point-mass model leaves out. lag=None
makes the inputs act instantly.

    from energy_mpc import Simulator
    from energy_mpc.wind import ErrorModel, cases

    case = cases.get("headwind")
    sim = Simulator(case.forecast, ErrorModel().sample(seed=1))
    log = sim.run(policy, case.s0, case.goal, u0)   # policy(t, s) -> u = [delta_t, alpha]
    log.summary()
    log.save("results/runs/example.npz")            # Log.load(...) reads it back
"""
import json
from dataclasses import dataclass, field

import numpy as np

from .model import params as P
from .model.dynamics import make_rhs
from .wind.errors import ErrorModel


@dataclass
class Log:
    t: np.ndarray        # (n,)   time [s]
    s: np.ndarray        # (n, 4) state [x, z, V, gamma]
    u: np.ndarray        # (n, 2) commanded input held over the substep that ended at t
    u_act: np.ndarray    # (n, 2) actual (lagged) input at t
    w: np.ndarray        # (n, 2) true wind at the plane
    q: np.ndarray        # (n, 4) forecast errors [eps_x, eps_z, e_x, e_z]
    P_b: np.ndarray      # (n,)   battery power [W]
    E_b: np.ndarray      # (n,)   battery energy used so far [J]
    goal: tuple
    end: str             # "goal", "t_end", or why the flight was stopped
    ctrl: dict = field(default_factory=dict)   # controller's own log (one row per MPC step)
    meta: dict = field(default_factory=dict)   # case, controller, seed, ... (JSON-able)

    @property
    def reached(self):
        return self.end == "goal"

    def summary(self):
        d0 = np.hypot(self.s[0, 0] - self.goal[0], self.s[0, 1] - self.goal[1])
        d1 = np.hypot(self.s[-1, 0] - self.goal[0], self.s[-1, 1] - self.goal[1])
        return {
            "end": self.end,
            "time [s]": float(self.t[-1]),
            "battery energy [J]": float(self.E_b[-1]),
            "energy per meter gained [J/m]": float(self.E_b[-1] / (d0 - d1)) if d0 > d1 else np.nan,
            "final distance to goal [m]": float(d1),
        }

    _ARRAYS = ["t", "s", "u", "u_act", "w", "q", "P_b", "E_b"]

    def save(self, path):
        """Save to a .npz file (folders are created)."""
        from pathlib import Path
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        arrays = {k: getattr(self, k) for k in self._ARRAYS}
        arrays.update({"ctrl_" + k: np.asarray(v) for k, v in self.ctrl.items()})
        np.savez_compressed(path, goal=np.array(self.goal), end=np.array(self.end),
                            meta=np.array(json.dumps(self.meta)), **arrays)

    @classmethod
    def load(cls, path):
        d = np.load(path, allow_pickle=False)
        ctrl = {k[5:]: d[k] for k in d.files if k.startswith("ctrl_")}
        return cls(*(d[k] for k in cls._ARRAYS), goal=tuple(d["goal"].tolist()), end=str(d["end"]),
                   ctrl=ctrl, meta=json.loads(str(d["meta"])))


class Simulator:
    def __init__(self, forecast, errors=None, dt_sub=0.02, lag=(P.TAU_T, P.TAU_ALPHA)):
        """forecast: WindField. errors: ErrorTrace (None = perfect forecast).
        lag: actuator time constants (throttle, alpha) [s], or None for instant inputs."""
        self.rhs = make_rhs(forecast, "plant")
        self.errors = errors if errors is not None else ErrorModel.none().sample(0)
        self.dt_sub = dt_sub
        self.lag = None if lag is None else np.asarray(lag, float)
        r = self.errors.dt / dt_sub
        if abs(r - round(r)) > 1e-9:
            raise ValueError("dt_sub must divide the error grid step evenly")

    # -- one evaluation of the true dynamics
    def _eval(self, s, u, t, seg):
        q, qd = self.errors.at(t, seg)
        sdot, Pb, w, _ = self.rhs(s, u, q, qd)
        return np.array(sdot).ravel(), float(Pb), np.array(w).ravel(), q

    def actual_input(self, u_act, u_cmd, dt):
        """Lagged input dt seconds later (exact solution of the first-order lag)."""
        if self.lag is None:
            return np.asarray(u_cmd, float)
        return u_cmd + (u_act - u_cmd) * np.exp(-dt / self.lag)

    def substep(self, s, u_cmd, t, u_act=None):
        """RK4 over one substep h. Returns (s_next, battery energy used [J], u_act at the end)."""
        h, seg = self.dt_sub, self.errors.segment(t)
        u_act = u_cmd if u_act is None else u_act
        ua0, uah, ua1 = (self.actual_input(u_act, u_cmd, d) for d in (0.0, h / 2, h))
        k1, p1, _, _ = self._eval(s, ua0, t, seg)
        k2, p2, _, _ = self._eval(s + h / 2 * k1, uah, t + h / 2, seg)
        k3, p3, _, _ = self._eval(s + h / 2 * k2, uah, t + h / 2, seg)
        k4, p4, _, _ = self._eval(s + h * k3, ua1, t + h, seg)
        return (s + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4), h / 6 * (p1 + 2 * p2 + 2 * p3 + p4), ua1)

    def measured_wind(self, t, s):
        """True wind at the plane (ground velocity minus air velocity), for a wind estimator."""
        return self._eval(np.asarray(s, float), np.zeros(2), t, None)[2]

    def run(self, policy, s0, goal, u0=None, t_end=900.0, dt_ctrl=P.DT, r_goal=P.R_G):
        """Closed loop: every dt_ctrl, u = policy(t, s); hold u and integrate. A policy with a
        `measure(t, s, w)` method is first given the wind at the plane (a wind sensor).
        u0: actual input at t = 0 (the trim input for a start in trim); None = the first command."""
        if t_end > self.errors.t_end:
            raise ValueError("t_end is longer than the sampled errors; sample with a larger t_end")
        n_sub = int(round(dt_ctrl / self.dt_sub))
        s, t, E = np.array(s0, float), 0.0, 0.0
        ua = None if u0 is None else np.asarray(u0, float)
        _, Pb, w, q = self._eval(s, np.zeros(2), t, None)
        rows = [(t, s, np.full(2, np.nan), np.full(2, np.nan) if ua is None else ua, w, q, np.nan, E)]
        end = "t_end"
        while t < t_end - 1e-9 and end == "t_end":
            if hasattr(policy, "measure"):           # wind sensor: true wind at the plane, now
                policy.measure(t, s.copy(), np.array(w, float))
            u = np.asarray(policy(t, s.copy()), float).ravel()
            ua = u if ua is None else ua
            for _ in range(n_sub):
                s, dE, ua = self.substep(s, u, t, ua)
                t, E = t + self.dt_sub, E + dE
                _, Pb, w, q = self._eval(s, ua, t, self.errors.segment(t - 1e-9))
                rows.append((t, s, u, ua, w, q, Pb, E))
                if np.hypot(s[0] - goal[0], s[1] - goal[1]) <= r_goal:
                    end = "goal"
                elif not np.all(np.isfinite(s)):
                    end = "stopped: state is NaN"
                elif s[1] <= 0.0:
                    end = "stopped: hit the ground"
                elif s[2] <= 0.5 * P.V_MIN:
                    end = "stopped: airspeed below half of V_min"
                if end != "t_end":
                    break
        cols = list(zip(*rows))
        return Log(*(np.array(c) for c in cols), goal=tuple(goal), end=end)
