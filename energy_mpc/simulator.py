"""
The simulated plane: flies the X8 model through the TRUE wind (forecast plus errors).

Each controller step (0.5 s) the input is held constant and the state is advanced with fine fixed RK4
substeps (default 0.02 s). Battery energy is integrated with the same RK4 weights. The run stops when
the plane is within r_goal of the goal, leaves the safe envelope, or reaches t_end.

    from energy_mpc import Simulator
    from energy_mpc.wind import ErrorModel, cases

    case = cases.get("headwind")
    sim = Simulator(case.forecast, ErrorModel().sample(seed=1))
    log = sim.run(policy, case.s0, case.goal)       # policy(t, s) -> u = [delta_t, alpha]
    log.summary()
"""
from dataclasses import dataclass

import numpy as np

from .model import params as P
from .model.dynamics import make_rhs
from .wind.errors import ErrorModel


@dataclass
class Log:
    t: np.ndarray        # (n,)   time [s]
    s: np.ndarray        # (n, 4) state [x, z, V, gamma]
    u: np.ndarray        # (n, 2) input held over the substep that ended at t
    w: np.ndarray        # (n, 2) true wind at the plane
    q: np.ndarray        # (n, 4) forecast errors [eps_x, eps_z, e_x, e_z]
    P_b: np.ndarray      # (n,)   battery power [W]
    E_b: np.ndarray      # (n,)   battery energy used so far [J]
    goal: tuple
    end: str             # "goal", "t_end", or why the flight was stopped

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


class Simulator:
    def __init__(self, forecast, errors=None, dt_sub=0.02):
        """forecast: WindField. errors: ErrorTrace (None = perfect forecast)."""
        self.rhs = make_rhs(forecast, "plant")
        self.errors = errors if errors is not None else ErrorModel.none().sample(0)
        self.dt_sub = dt_sub
        r = self.errors.dt / dt_sub
        if abs(r - round(r)) > 1e-9:
            raise ValueError("dt_sub must divide the error grid step evenly")

    # -- one evaluation of the true dynamics
    def _eval(self, s, u, t, seg):
        q, qd = self.errors.at(t, seg)
        sdot, Pb, w, _ = self.rhs(s, u, q, qd)
        return np.array(sdot).ravel(), float(Pb), np.array(w).ravel(), q

    def substep(self, s, u, t):
        """RK4 over one substep h. Returns (s_next, battery energy used [J])."""
        h, seg = self.dt_sub, self.errors.segment(t)
        k1, p1, _, _ = self._eval(s, u, t, seg)
        k2, p2, _, _ = self._eval(s + h / 2 * k1, u, t + h / 2, seg)
        k3, p3, _, _ = self._eval(s + h / 2 * k2, u, t + h / 2, seg)
        k4, p4, _, _ = self._eval(s + h * k3, u, t + h, seg)
        return s + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4), h / 6 * (p1 + 2 * p2 + 2 * p3 + p4)

    def measured_wind(self, t, s):
        """True wind at the plane (ground velocity minus air velocity), for a wind estimator."""
        return self._eval(np.asarray(s, float), np.zeros(2), t, None)[2]

    def run(self, policy, s0, goal, t_end=900.0, dt_ctrl=P.DT, r_goal=P.R_G):
        """Closed loop: every dt_ctrl, u = policy(t, s); hold u and integrate."""
        if t_end > self.errors.t_end:
            raise ValueError("t_end is longer than the sampled errors; sample with a larger t_end")
        n_sub = int(round(dt_ctrl / self.dt_sub))
        s, t, E = np.array(s0, float), 0.0, 0.0
        _, Pb, w, q = self._eval(s, np.zeros(2), t, None)
        rows = [(t, s, np.full(2, np.nan), w, q, np.nan, E)]
        end = "t_end"
        while t < t_end - 1e-9 and end == "t_end":
            u = np.asarray(policy(t, s.copy()), float).ravel()
            for _ in range(n_sub):
                s, dE = self.substep(s, u, t)
                t, E = t + self.dt_sub, E + dE
                _, Pb, w, q = self._eval(s, u, t, self.errors.segment(t - 1e-9))
                rows.append((t, s, u, w, q, Pb, E))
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
        return Log(np.array(cols[0]), np.array(cols[1]), np.array(cols[2]), np.array(cols[3]),
                   np.array(cols[4]), np.array(cols[5]), np.array(cols[6]), tuple(goal), end)
