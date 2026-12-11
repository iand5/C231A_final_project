"""
eta_ref from the wind forecast, and an energy MPC that updates it at every re-plan.

The matched eta_ref for a wind (w_x, w_z), as in Eric's uniform-wind study:
    V*      = best_speed(w_x, w_z)                 the speed-to-fly table the wind baseline uses
    dt*     = throttle that holds altitude at V*    clipped to >= 0 (strong lift: motor off)
    eta*    = marginal efficiency d(T V)/d(P_b) at (V*, dt*)     (flightlab.model.trim.eta_ref)
It is tabulated once on the speed-to-fly grid and interpolated.

Three ways to set eta_ref in the energy MPC:
    fixed      0.45 (the current design)
    flight     one value per flight: eta* averaged over the forecast along the route at the start
               altitude (the "set eta_ref per flight from the forecast" option Landon and Eric raised)
    replan     a new value before every solve: eta* averaged over the forecast at the points of the
               last plan (the window the plane is about to fly). New here.

Nothing in flightlab/ is changed: ScheduledEnergyMPC subclasses EnergyMPC and turns eta_ref into a
solver parameter. With schedule="fixed" it is the same controller as EnergyMPC.
"""
from functools import lru_cache

import numpy as np
from scipy.interpolate import RegularGridInterpolator

from flightlab.model import params as P
from flightlab.model.dynamics import battery_power, mech_energy
from flightlab.model.speed_to_fly import WX, WZ, best_speed
from flightlab.model.trim import eta_ref, trim
from flightlab.mpc.energy import EnergyMPC

ETA_RANGE = (0.35, 0.65)     # eta_ref is kept in this range


def matched_eta_point(wx, wz):
    """(eta*, V*, dt*) for one wind."""
    V = float(best_speed(wx, wz))
    g = float(np.arcsin(np.clip(-wz / V, -1, 1)))
    _, dt, ok = trim(V, gamma=g, full_output=True)
    dt = 0.0 if (not ok and wz > 0) else min(max(float(dt), 0.0), 1.0)
    return float(eta_ref(V, dt)), V, dt


@lru_cache(maxsize=None)
def _interp():
    tab = np.array([[matched_eta_point(wx, wz)[0] for wz in WZ] for wx in WX])
    return RegularGridInterpolator((WX, WZ), tab, bounds_error=False, fill_value=None)


def matched_eta(wx, wz=0.0):
    """eta* for wind (wx, wz); accepts arrays."""
    wx, wz = np.broadcast_arrays(np.clip(wx, WX[0], WX[-1]), np.clip(wz, WZ[0], WZ[-1]))
    e = _interp()(np.stack([np.ravel(wx), np.ravel(wz)], axis=1)).reshape(np.shape(wx))
    return np.clip(e, *ETA_RANGE)


def eta_along(field, xs, zs):
    """Mean eta* of a WindField over the points (xs, zs)."""
    w = np.array([field(x, z)[0] for x, z in zip(xs, zs)])
    return float(np.mean(matched_eta(w[:, 0], w[:, 1])))


def eta_for_flight(field, goal, z0, n=151):
    """One eta_ref for the whole flight: eta* averaged along the straight route at the start altitude."""
    xs = np.linspace(0.0, goal[0], n)
    return eta_along(field, xs, np.full(n, z0))


class ScheduledEnergyMPC(EnergyMPC):
    """EnergyMPC with eta_ref as a parameter. schedule: 'fixed' (eta_ref as given), 'flight' (one value
    from the forecast along the route) or 'replan' (a new value before each solve)."""
    name = "energy_scheduled"

    def __init__(self, forecast, goal, u_prev, schedule="replan", z0=100.0, **kw):
        self.schedule = schedule
        super().__init__(forecast, goal, u_prev, **kw)
        if schedule == "flight":
            self.eta_ref = eta_for_flight(forecast, goal, z0)

    def _cost(self):
        S, U, N, dt = self.S, self.U, self.N, self.dt
        self.p_lam, self.p_eta = self.opti.parameter(), self.opti.parameter()
        self.E_used = sum(battery_power(S[2, k], U[0, k]) * dt for k in range(N))
        self.E_credit = (mech_energy(S[1, N], S[2, N]) - mech_energy(S[1, 0], S[2, 0])) / self.p_eta
        self.d0, self.dN = self.distance(S[0, 0], S[1, 0]), self.distance(S[0, N], S[1, N])
        return self.E_used - self.E_credit + self.p_lam * self.dN

    def _before_solve(self, t, s):
        if self.schedule == "replan":
            if self.plan_S is None:
                pts = np.asarray(s)[None, :]
            else:                                    # the window about to be flown: last plan, shifted
                pts = np.vstack([np.asarray(s)[None, :], self.plan_S.T[2:]])
            self.eta_ref = eta_along(self.forecast, pts[:, 0], pts[:, 1])
        self.opti.set_value(self.p_eta, self.eta_ref)
        self._eta_used = self.eta_ref
        super()._before_solve(t, s)

    def _after_solve(self, sol, row):
        row["eta_ref"] = self._eta_used
        super()._after_solve(sol, row)
