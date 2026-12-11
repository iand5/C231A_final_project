"""
Fly one scenario with one controller, and score the flight against the optimal route.

    fly(sc, "blind", theta)     the no-forecast MPC with the numbers in theta (dict; {} = untrained)
    fly(sc, "energy")           the energy MPC that sees the whole wind field (flightlab, unchanged)
    fly(sc, "WO")               the measured-wind baseline
    residuals(log, opt)         what training squares and sums
    score(log, opt)             numbers for the tables

Least-squares error from the optimal route: at every 25 m along the route, the altitude difference
divided by SIGMA_Z and the airspeed difference divided by SIGMA_V (so 5 m off in altitude counts as
much as 0.5 m/s off in speed). A flight that stops early gets FAIL for every point it did not reach.
The wind is the true field with no forecast errors: this controller has no forecast to be wrong.
"""
import numpy as np

from flightlab import Simulator
from flightlab.model import params as P, trim_state
from flightlab.model.dynamics import mech_energy

from . import winds
from .controller import BlindEnergyMPC

XS = np.arange(25.0, 1476.0, 25.0)
SIGMA_Z, SIGMA_V, FAIL = 5.0, 0.5, 10.0
BASELINES = {"WO": "Baseline_wind_optimized", "ZW": "Baseline_zero_wind_optimized", "energy": "energy"}


def fly(sc, controller="blind", theta=None, errors=None, t_end=600.0):
    from flightlab.mpc import CONTROLLERS
    f, goal = winds.field(sc), winds.goal(sc)
    s0, u0 = trim_state(P.V_C, winds.Z0, 0.0)
    if controller == "blind":
        mpc = BlindEnergyMPC(None, goal, u0, **(theta or {}))
    else:
        mpc = CONTROLLERS[BASELINES[controller]](f, goal, u0)
    log = Simulator(f, errors).run(mpc, s0, goal, u0=u0, t_end=t_end)
    log.ctrl = mpc.log()
    log.meta = {"scenario": sc["name"], "controller": controller, "theta": theta or {}}
    return log


def on_grid(x, y):
    """y at XS (NaN past the last x)."""
    return np.interp(XS, x, y, right=np.nan)


def residuals(log, opt):
    rz = (on_grid(log.s[:, 0], log.s[:, 1]) - on_grid(opt["s"][:, 0], opt["s"][:, 1])) / SIGMA_Z
    rv = (on_grid(log.s[:, 0], log.s[:, 2]) - on_grid(opt["s"][:, 0], opt["s"][:, 2])) / SIGMA_V
    r = np.concatenate([rz, rv])
    if not log.reached:
        r[np.isnan(r)] = FAIL
    return np.nan_to_num(r) / np.sqrt(len(r))


def fair_energy(log):
    E = mech_energy(log.s[:, 1], log.s[:, 2])
    return float(log.E_b[-1] - (E[-1] - E[0]) / P.ETA_REF)


def optimum_fair(opt):
    return float(opt["E_b"]) - float(opt["stored"]) / P.ETA_REF


def score(log, opt):
    from experiments.custom.study import BREACH_TOL, breach_time
    dz = on_grid(log.s[:, 0], log.s[:, 1]) - on_grid(opt["s"][:, 0], opt["s"][:, 1])
    dv = on_grid(log.s[:, 0], log.s[:, 2]) - on_grid(opt["s"][:, 0], opt["s"][:, 2])
    fe, fo = fair_energy(log), optimum_fair(opt)
    bt = breach_time(log)
    return {"reached": bool(log.reached), "clean": bool(log.reached and bt <= BREACH_TOL),
            "breach_s": bt, "loss": float(np.sum(residuals(log, opt) ** 2)),
            "rms_z": float(np.sqrt(np.nanmean(dz**2))), "rms_V": float(np.sqrt(np.nanmean(dv**2))),
            "fair_J": fe, "optimum_J": fo, "over_optimum_pct": 100.0 * (fe - fo) / fo,
            "time_s": float(log.t[-1]), "V_min": float(log.s[:, 2].min()),
            "solve_ms": float(1e3 * np.mean(log.ctrl["solve_time"])) if log.ctrl else np.nan}
