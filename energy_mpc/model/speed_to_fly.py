"""
Best-range airspeed for a given wind while holding altitude ("speed to fly"), for the fair baseline.

For horizontal wind w_x and vertical wind w_z, holding altitude needs an air-relative climb angle
gamma_a with V sin(gamma_a) = -w_z. The battery energy per meter of ground covered is

    e(V) = P_b(V, delta_t(V, gamma_a)) / (V cos(gamma_a) + w_x)

and the best airspeed V* minimizes it. A headwind or sinking air raises V*; a tailwind or rising
air lowers it. If holding altitude would need negative throttle (strong rising air, where the trim
has no solution), power is 0 and the slowest such speed is picked.

The table is computed once per process (about 2 s) and then interpolated:

    from energy_mpc.model.speed_to_fly import best_speed
    best_speed(-6.0, 0.0)      # about 14.8 m/s in a 6 m/s headwind
"""
from functools import lru_cache

import numpy as np
from scipy.interpolate import RegularGridInterpolator

from . import params as P
from .dynamics import battery_power_np
from .trim import trim

WX = np.arange(-10.0, 10.01, 1.0)        # horizontal wind grid [m/s]
WZ = np.arange(-4.0, 4.01, 0.5)          # vertical wind grid [m/s]
VS = np.arange(P.V_MIN, 25.0001, 0.1)    # airspeeds searched [m/s]


@lru_cache(maxsize=None)
def _table():
    """(V*, e*) on the (WX, WZ) grid."""
    power = np.full((len(WZ), len(VS)), np.inf)          # battery power to hold altitude
    gam_a = np.zeros_like(power)
    for i, wz in enumerate(WZ):
        guess = (0.05, 0.2)
        for j, V in enumerate(VS):
            g = np.arcsin(np.clip(-wz / V, -1, 1))
            a, dt, ok = trim(V, gamma=g, guess=guess, full_output=True)
            gam_a[i, j] = g
            if not ok:            # no throttle setting can hold it: too much rising air (or too much sink)
                power[i, j] = 0.0 if wz > 0 else np.inf
                guess = (0.05, 0.2)
                continue
            guess = (a, dt)
            if dt <= 0.0:
                power[i, j] = 0.0
            elif dt <= 1.0 and P.ALPHA_MIN <= a <= P.ALPHA_MAX:
                power[i, j] = battery_power_np(V, dt)
    vstar = np.zeros((len(WX), len(WZ)))
    estar = np.zeros_like(vstar)
    for k, wx in enumerate(WX):
        ground = VS[None, :] * np.cos(gam_a) + wx
        e = np.where(ground > 0.5, power / np.maximum(ground, 0.5), np.inf)
        j = np.argmin(e, axis=1)                           # first (slowest) minimizer
        vstar[k] = VS[j]
        estar[k] = e[np.arange(len(WZ)), j]
    return vstar, estar


@lru_cache(maxsize=None)
def _interp():
    vstar, estar = _table()
    return (RegularGridInterpolator((WX, WZ), vstar, bounds_error=False, fill_value=None),
            RegularGridInterpolator((WX, WZ), estar, bounds_error=False, fill_value=None))


def best_speed(wx, wz=0.0):
    """Best-range airspeed [m/s] for wind (wx, wz), holding altitude. Accepts arrays."""
    wx, wz = np.broadcast_arrays(np.clip(wx, WX[0], WX[-1]), np.clip(wz, WZ[0], WZ[-1]))
    v = _interp()[0](np.stack([wx.ravel(), wz.ravel()], axis=1)).reshape(wx.shape)
    return np.clip(v, P.V_MIN, P.V_MAX)


def best_energy_per_meter(wx, wz=0.0):
    """Battery energy per meter [J/m] at the best speed for wind (wx, wz)."""
    wx, wz = np.broadcast_arrays(np.clip(wx, WX[0], WX[-1]), np.clip(wz, WZ[0], WZ[-1]))
    return _interp()[1](np.stack([wx.ravel(), wz.ravel()], axis=1)).reshape(wx.shape)
