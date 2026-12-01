"""
Forecast errors (docs/model_and_mpc.md, section 1): four slowly drifting Gauss-Markov errors

    q = [eps_x, eps_z, e_x, e_z]
        eps: scale error (unitless; 0.2 = forecast wind 20% too weak)
        e:   added error [m/s] (wind the forecast missed)

    q_{k+1} = a q_k + sigma sqrt(1 - a^2) n_k,   a = exp(-dt / tau),   n_k standard normal

Each error starts at a random value of typical size sigma (already drifted) and is linearly
interpolated between the dt grid points, so its rate qdot is defined (constant within a step).
The errors depend on time only, so with the same seed both controllers meet the same errors.
"""
from dataclasses import dataclass

import numpy as np


@dataclass
class ErrorModel:
    sigma_eps: tuple = (0.2, 0.2)     # scale error, horizontal and vertical [-]
    sigma_e: tuple = (0.5, 0.3)       # added error, horizontal and vertical [m/s]
    tau: float = 30.0                 # correlation time [s]
    dt: float = 0.5                   # grid step [s]

    @classmethod
    def none(cls):
        """Perfect forecast (all errors zero)."""
        return cls(sigma_eps=(0.0, 0.0), sigma_e=(0.0, 0.0))

    @property
    def sigma(self):
        return np.array([*self.sigma_eps, *self.sigma_e], dtype=float)

    def sample(self, seed, t_end=1200.0):
        """Draw one error history on [0, t_end] from a fixed seed."""
        rng = np.random.default_rng(seed)
        n = int(np.ceil(t_end / self.dt)) + 2
        a = np.exp(-self.dt / self.tau)
        sig = self.sigma
        Q = np.zeros((n, 4))
        Q[0] = sig * rng.standard_normal(4)
        kick = sig * np.sqrt(1 - a**2)
        for k in range(n - 1):
            Q[k + 1] = a * Q[k] + kick * rng.standard_normal(4)
        return ErrorTrace(Q, self.dt)


class ErrorTrace:
    """One sampled error history. at(t) -> (q, qdot), each shape (4,)."""

    def __init__(self, Q, dt):
        self.Q, self.dt = np.asarray(Q, float), dt
        self.t_end = (len(self.Q) - 1) * dt

    def segment(self, t):
        return int(np.floor(t / self.dt + 1e-9))

    def at(self, t, seg=None):
        """Errors and their rates at time t. `seg` pins the grid segment (for RK4 stages that land
        exactly on a grid point)."""
        k = self.segment(t) if seg is None else seg
        if t > self.t_end + 1e-9 or k < 0:
            raise ValueError(f"t = {t:.2f} s is outside the sampled errors [0, {self.t_end:.1f}] s; "
                             "sample with a larger t_end")
        k = min(k, len(self.Q) - 2)
        slope = (self.Q[k + 1] - self.Q[k]) / self.dt
        return self.Q[k] + slope * (t - k * self.dt), slope
