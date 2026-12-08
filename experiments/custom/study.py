"""
The custom-wind study: fly every controller through the custom fields, with a perfect forecast, with
drifting forecast errors, and with the route features forecast in the wrong place.

    python -m experiments.custom.study                     # everything (cached flights are reused)
    python -m experiments.custom.study --groups perfect    # one group
    python -m experiments.custom.study --workers 12 --fresh

Groups:
    perfect   every field, every controller, perfect forecast; plus the trip optimum
    errors    every field, error kind "both" at 1x and 2x the default size, seeds 1-5
    shift     front, front_lift, street with the forecast features 150 m early or late
              (forecast users only: the zero-wind and measured-wind baselines ignore the forecast)
    sweep     every field, perfect forecast, energy MPC with eta_ref fixed at 0.46 ... 0.50
              (with E045 from the perfect group: what one value costs when the route's wind is unknown)

Controllers (short names used in the tables):
    ZW       Baseline_zero_wind_optimized      still-air best speed, holds altitude
    WO       Baseline_wind_optimized           best speed for the wind measured over the last 5 s
    FO       Baseline_forecast_wind_optimized  best speed for the forecast wind along the plan
    E045     energy MPC, eta_ref = 0.45        current design (flightlab EnergyMPC, unchanged)
    Eflight  energy MPC, one eta_ref per flight from the forecast
    Ereplan  energy MPC, eta_ref from the forecast before every solve
    Ereplan_m  Ereplan planning with V >= V_MIN + 0.8 m/s instead of + 0.3 (a larger speed margin)
    Eoracle  energy MPC with eta_ref = the median marginal efficiency of the trip optimum (needs the
             true wind in advance: an upper bound, perfect-forecast group only)

Flights are cached in results/custom/runs/ (not in git). The table goes to reports/custom/summary.csv.
A flight is clean if it reaches the goal and breaks no limit for more than 0.5 s (same rule as
Landon's and Eric's studies). Fair energy is priced at 0.45 for every flight.
"""
import argparse
import csv
import os
from dataclasses import asdict, dataclass
from multiprocessing import Pool
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
RUNS = ROOT / "results" / "custom" / "runs"
OUT = ROOT / "reports" / "custom"
Z0 = 100.0
BREACH_TOL = 0.5          # [s]
CONE_TOL = 1.0            # [m] the goal cone is a soft limit; the lagged plane sits up to ~0.6 m out
SEEDS = (1, 2, 3, 4, 5)
SHIFTS = (-150.0, 150.0)
SHIFT_FIELDS = ("front", "front_lift", "street")
SWEEP = (0.46, 0.47, 0.48, 0.49, 0.50)
GROUPS = ("perfect", "errors", "shift", "sweep")

CONTROLLERS = {
    "ZW": ("Baseline_zero_wind_optimized", {}),
    "WO": ("Baseline_wind_optimized", {}),
    "FO": ("Baseline_forecast_wind_optimized", {}),
    "E045": ("energy", {}),
    "Eflight": ("scheduled", {"schedule": "flight"}),
    "Ereplan": ("scheduled", {"schedule": "replan"}),
    "Ereplan_m": ("scheduled", {"schedule": "replan", "v_backoff": 0.8}),
}
ORACLE = "Eoracle"
ALL = tuple(CONTROLLERS)
FORECAST_USERS = ("FO", "E045", "Eflight", "Ereplan", "Ereplan_m")


@dataclass(frozen=True)
class Spec:
    group: str
    field: str
    controller: str
    seed: int = -1            # -1: perfect forecast
    scale: float = 0.0
    shift: float = 0.0        # forecast features moved by this much [m]; the true wind is not

    @property
    def key(self):
        err = "perfect" if self.seed < 0 else f"both{self.scale:g}_s{self.seed}"
        sh = f"_shift{self.shift:+g}" if self.shift else ""
        return f"{self.field}__{self.controller}__{err}{sh}"

    @property
    def path(self):
        return RUNS / f"{self.key}.npz"


def specs(groups=GROUPS):
    from experiments.custom.fields import NAMES
    out = []
    for g in groups:
        for f in NAMES:
            if g == "perfect":
                out += [Spec(g, f, c) for c in ALL + ("optimum", ORACLE)]
            elif g == "errors":
                out += [Spec(g, f, c, s, sc) for sc in (1.0, 2.0) for s in SEEDS for c in ALL]
            elif g == "shift" and f in SHIFT_FIELDS:
                out += [Spec(g, f, c, shift=sh) for sh in SHIFTS for c in FORECAST_USERS]
            elif g == "sweep":
                out += [Spec(g, f, fixed_name(v)) for v in SWEEP]
    return out


def fixed_name(eta):
    """Controller name of the energy MPC with eta_ref fixed at eta, e.g. Efix0.47."""
    return f"Efix{eta:.2f}"


def optimum_eta(field_name):
    """Median marginal efficiency d(T V)/d(P_b) of the trip optimum, where the motor is on."""
    from flightlab.model.trim import eta_ref
    o = np.load(Spec("perfect", field_name, "optimum").path)
    s, u = o["s"][:-1], o["u"]
    on = (u[:, 0] > 0.02) & (s[:, 0] > 50.0) & (s[:, 0] < 1400.0)
    return float(np.median([eta_ref(V, d) for V, d in zip(s[on, 2], u[on, 0])]))


def make_controller(name, belief, goal, u0, field_name=None):
    from experiments.custom.eta import ScheduledEnergyMPC
    from flightlab.mpc import CONTROLLERS as FL
    import flightlab.mpc.common as common
    if name == ORACLE:
        return ScheduledEnergyMPC(belief, goal, u0, schedule="fixed", eta_ref=optimum_eta(field_name))
    if name.startswith("Efix"):
        return ScheduledEnergyMPC(belief, goal, u0, schedule="fixed", eta_ref=float(name[4:]))
    cls_name, kw = CONTROLLERS[name]
    kw = dict(kw)
    backoff = kw.pop("v_backoff", None)
    if cls_name == "scheduled":
        if backoff is None:
            return ScheduledEnergyMPC(belief, goal, u0, z0=Z0, **kw)
        # The planning speed margin V_BACKOFF is a module constant read when the problem is built;
        # set it for this one controller only, without editing flightlab.
        old, common.V_BACKOFF = common.V_BACKOFF, backoff
        try:
            return ScheduledEnergyMPC(belief, goal, u0, z0=Z0, **kw)
        finally:
            common.V_BACKOFF = old
    return FL[cls_name](belief, goal, u0, **kw)


def fly(spec, save=True):
    from experiments.custom.fields import case
    from experiments.run_case import error_model
    from flightlab import Simulator
    from flightlab.model import params as P, trim_state

    true, belief = case(spec.field), case(spec.field, spec.shift)
    s0, u0 = trim_state(P.V_C, Z0, 0.0)
    errors = None
    if spec.seed >= 0 and spec.scale > 0:
        errors = error_model(spec.scale, "both").sample(spec.seed, t_end=610.0)
    mpc = make_controller(spec.controller, belief.forecast, true.goal, u0, spec.field)
    sim = Simulator(true.forecast, errors, lag=(P.TAU_T, P.TAU_ALPHA))
    log = sim.run(mpc, s0, true.goal, u0=u0, t_end=600.0)
    log.ctrl = mpc.log()
    log.meta = {"spec": asdict(spec), "key": spec.key, "description": true.description}
    if save:
        log.save(spec.path)
    return log


def cone_excess(log):
    from flightlab.model import params as P
    x, z = log.s[1:, 0], log.s[1:, 1]
    xG, zG = log.goal
    return np.abs(z - zG) - (P.R_G / 2 + P.CONE_SLOPE * np.maximum(xG - x, 0.0))


def breach_time(log):
    """Seconds outside a state limit (speed, altitude, flight-path angle, goal cone beyond CONE_TOL)."""
    from flightlab.model import params as P
    _, z, V, gam = log.s[1:].T
    e = 1e-6
    bad = ((V < P.V_MIN - e) | (V > P.V_MAX + e) | (z < P.Z_MIN - e) | (z > P.Z_MAX + e)
           | (np.abs(gam) > P.GAMMA_MAX + e) | (cone_excess(log) > CONE_TOL))
    return float(bad.sum() * (log.t[1] - log.t[0]))


def row_of(spec, log):
    from analysis.metrics import metrics
    from flightlab.model import params as P
    m = metrics(log)
    z, V = log.s[:, 1], log.s[:, 2]
    dt = log.t[1] - log.t[0]
    row = {**asdict(spec), "key": spec.key, **m}
    row["z max [m]"], row["z min [m]"] = float(z.max()), float(z.min())
    row["time near V_min [s]"] = float(np.sum(V[1:] < P.V_MIN + 0.5) * dt)
    row["breach time [s]"] = breach_time(log)
    row["clean"] = bool(log.reached and row["breach time [s]"] <= BREACH_TOL)
    c = log.ctrl
    if c:
        row["iterations mean"] = float(np.mean(c["iterations"]))
        row["iterations max"] = int(np.max(c["iterations"]))
        if "eta_ref" in c:
            eta = np.asarray(c["eta_ref"], float)
            row["eta_ref mean"], row["eta_ref min"], row["eta_ref max"] = (
                float(eta.mean()), float(eta.min()), float(eta.max()))
    return row


def optimum_row(spec, o):
    from flightlab.model import params as P
    s = np.asarray(o["s"])
    return {**asdict(spec), "key": spec.key, "reached goal": bool(o["ok"]),
            "end": "goal" if o["ok"] else "not converged", "time [s]": float(np.asarray(o["t"])[-1]),
            "battery energy [J]": float(o["E_b"]), "stored energy change [J]": float(o["stored"]),
            "fair energy [J]": float(o["E_b"]) - float(o["stored"]) / P.ETA_REF,
            "final altitude error [m]": float(s[-1, 1] - Z0), "min airspeed [m/s]": float(s[:, 2].min()),
            "z max [m]": float(s[:, 1].max()), "z min [m]": float(s[:, 1].min()),
            "breach time [s]": 0.0, "clean": bool(o["ok"])}


def one(args):
    spec, fresh = args
    if spec.controller == "optimum":
        from experiments.custom.fields import case
        from experiments.custom.optimum import trip_optimum
        if spec.path.exists() and not fresh:
            d = np.load(spec.path)
            o = {k: d[k] for k in d.files}
            o["ok"], o["E_b"], o["stored"] = bool(o["ok"]), float(o["E_b"]), float(o["stored"])
        else:
            c = case(spec.field)
            o = trip_optimum(c.forecast, c.goal, Z0)
            spec.path.parent.mkdir(parents=True, exist_ok=True)
            np.savez_compressed(spec.path, **o)
        return optimum_row(spec, o)
    from flightlab.simulator import Log
    log = Log.load(spec.path) if spec.path.exists() and not fresh else fly(spec)
    return row_of(spec, log)


def run(groups, workers, fresh=False):
    todo = specs(groups)
    # the oracle needs its field's trip optimum: compute those first
    first = [s for s in todo if s.controller == "optimum"]
    with Pool(workers) as pool:
        pre = pool.map(one, [(s, fresh) for s in first])
    todo = [s for s in todo if s.controller != "optimum"]
    print(f"{len(todo)} flights, {sum(not s.path.exists() for s in todo)} to fly", flush=True)
    rows = list(pre)
    with Pool(workers) as pool:
        for i, r in enumerate(pool.imap_unordered(one, [(s, fresh) for s in todo]), 1):
            rows.append(r)
            if i % 20 == 0 or i == len(todo):
                print(f"  {i}/{len(todo)}", flush=True)
    return rows


def write_csv(rows, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    keys = list(dict.fromkeys(k for r in rows for k in r))
    rows = sorted(rows, key=lambda r: (r["group"], r["field"], r["key"]))
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--groups", nargs="+", default=list(GROUPS), choices=GROUPS)
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument("--fresh", action="store_true", help="fly again even if cached")
    a = ap.parse_args(argv)
    rows = run(a.groups, a.workers, a.fresh)
    old = []
    path = OUT / "summary.csv"
    if path.exists():                       # keep the rows of groups not run this time
        with open(path, newline="") as f:
            old = [r for r in csv.DictReader(f) if r["group"] not in a.groups]
    write_csv(old + rows, path)
    print("wrote", path)


if __name__ == "__main__":
    main()
