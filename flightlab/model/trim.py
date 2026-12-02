"""Steady flight (trim) in still air, and the marginal efficiency eta_ref."""
import numpy as np
from scipy.optimize import fsolve

from .dynamics import battery_power_np, f_np, thrust_np


def trim(V, z=100.0, gamma=0.0, guess=(0.05, 0.2), full_output=False):
    """Solve Vdot = gammadot = 0 at flight-path angle gamma for (alpha, delta_t).
    delta_t may come out below 0 or above 1 when no real throttle setting can hold that flight.
    full_output=True also returns whether the solve converged."""
    def eqs(v):
        r = f_np([0.0, z, V, gamma], [v[1], v[0]])
        return [r[2], r[3]]
    sol, _, ok, _ = fsolve(eqs, list(guess), xtol=1e-12, full_output=True)
    a, dt = float(sol[0]), float(sol[1])
    return (a, dt, ok == 1) if full_output else (a, dt)


def trim_state(V, z=100.0, x=0.0):
    """(s, u) for level trim at airspeed V."""
    a, dt = trim(V, z)
    return np.array([x, z, V, 0.0]), np.array([dt, a])


def eta_ref(V, dt, h=1e-6):
    """Marginal efficiency d(T V)/d(P_b) at fixed V, varying throttle."""
    T1, _ = thrust_np(V, dt)
    T2, _ = thrust_np(V, dt + h)
    return (T2 - T1) * V / (battery_power_np(V, dt + h) - battery_power_np(V, dt))
