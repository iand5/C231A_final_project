"""
The wind-shear study: wind that grows with altitude (experiments/shear/fields.py).

    python -m experiments.shear.study                     # everything (cached flights are reused)
    python -m experiments.shear.study --groups perfect    # one group
    python -m experiments.shear.study --workers 12 --fresh

Groups:
    perfect   six fields (tail/head 2, 4, 6 m/s at 100 m), every controller, perfect forecast,
              plus the trip optimum (least energy possible) of each field
    eta       tail4 and head4: the energy MPC with eta_ref fixed at 0.40, 0.42, 0.48, 0.50, 0.55
    errors    tail4 and head4: drifting forecast errors (kind "both") at 1x and 2x the default size,
              seeds 1-5
    belief    tail4 and head4: the forecast misses the shear ("uniform": the 100 m wind everywhere)
              or has its gradient 50% too weak ("half") or too strong ("x1.5"); forecast users only
    altprice  Ealt and EaltF (altitude-aware price, experiments/shear/altitude_price.py): all six
              fields perfect, the errors runs and the belief runs

Controllers (same short names as Dillon's custom-wind study):
    ZW       Baseline_zero_wind_optimized      still-air best speed, holds altitude
    WO       Baseline_wind_optimized           best speed for the wind measured over the last 5 s
    FO       Baseline_forecast_wind_optimized  best speed for the forecast wind along the plan
    E045     energy MPC, eta_ref = 0.45        current design (flightlab EnergyMPC, unchanged)
    Eflight  energy MPC, one eta_ref per flight from the forecast along the route at 100 m
    Eoracle  energy MPC with eta_ref = the median marginal efficiency of the trip optimum
    Ealt     energy MPC with an altitude-aware price per remaining meter (altitude_price.py), eta 0.45
    EaltF    the same with Eflight's eta_ref
    E0.40 ...  energy MPC with eta_ref fixed at that value (eta group)

The tools come from Dillon's branch (experiments/custom: ScheduledEnergyMPC, trip_optimum and the
breach rules). Nothing in flightlab/ is changed. Flights are cached in results/shear/runs/ (not in
git); the table goes to reports/archive/wind_shear/summary.csv. A flight is clean if it reaches the goal and
breaks no limit for more than 0.5 s. Fair energy is priced at 0.45 for every flight.
"""
import argparse
import csv
import os
from dataclasses import asdict, dataclass
from multiprocessing import Pool
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
RUNS = ROOT / "results" / "shear" / "runs"
OUT = ROOT / "reports" / "archive" / "wind_shear"
Z0 = 100.0
BREACH_TOL = 0.5
SEEDS = (1, 2, 3, 4, 5)
STUDY_FIELDS = ("tail4", "head4")
ETAS = (0.40, 0.42, 0.48, 0.50, 0.55)

CONTROLLERS = {
    "ZW": "Baseline_zero_wind_optimized",
    "WO": "Baseline_wind_optimized",
    "FO": "Baseline_forecast_wind_optimized",
    "E045": "energy",
    "Eflight": "flight",
    "Eoracle": "oracle",
    "Ealt": "altprice",
    "EaltF": "altprice_flight",
}
FORECAST_USERS = ("FO", "E045", "Eflight")
ALT_PRICE = ("Ealt", "EaltF")


@dataclass(frozen=True)
class Spec:
    group: str
    field: str
    controller: str
    seed: int = -1            # -1: perfect forecast
    scale: float = 0.0
    belief: str = "true"      # what the controller is told (fields.BELIEFS)

    @property
    def key(self):
        err = "perfect" if self.seed < 0 else f"both{self.scale:g}_s{self.seed}"
        b = "" if self.belief == "true" else f"_belief-{self.belief}"
        return f"{self.field}__{self.controller}__{err}{b}"

    @property
    def path(self):
        return RUNS / f"{self.key}.npz"


def specs(groups=("perfect", "eta", "errors", "belief", "altprice")):
    from experiments.shear.fields import NAMES
    out = []
    for g in groups:
        if g == "perfect":
            out += [Spec(g, f, c) for f in NAMES for c in ("optimum",) + tuple(CONTROLLERS)]
        elif g == "eta":
            out += [Spec(g, f, f"E{e:.2f}") for f in STUDY_FIELDS for e in ETAS]
        elif g == "errors":
            out += [Spec(g, f, c, s, sc) for f in STUDY_FIELDS for sc in (1.0, 2.0) for s in SEEDS
                    for c in ("ZW", "WO", "E045", "Eflight", "Eoracle")]
        elif g == "belief":
            out += [Spec(g, f, c, belief=b) for f in STUDY_FIELDS for b in ("uniform", "half", "x1.5")
                    for c in FORECAST_USERS]
        elif g == "altprice":
            out += [Spec(g, f, c) for f in NAMES for c in ALT_PRICE]
            out += [Spec(g, f, c, s, sc) for f in STUDY_FIELDS for sc in (1.0, 2.0) for s in SEEDS
                    for c in ALT_PRICE]
            out += [Spec(g, f, c, belief=b) for f in STUDY_FIELDS for b in ("uniform", "half", "x1.5")
                    for c in ALT_PRICE]
    return out


def optimum_eta(field_name):
    """Median marginal efficiency d(T V)/d(P_b) of the trip optimum where the motor is on."""
    from flightlab.model.trim import eta_ref
    o = np.load(Spec("perfect", field_name, "optimum").path)
    s, u = o["s"][:-1], o["u"]
    on = (u[:, 0] > 0.02) & (s[:, 0] > 50.0) & (s[:, 0] < 1400.0)
    return float(np.median([eta_ref(V, d) for V, d in zip(s[on, 2], u[on, 0])]))


def make_controller(name, belief, goal, u0, field_name):
    from experiments.custom.eta import ScheduledEnergyMPC
    from flightlab.mpc import CONTROLLERS as FL
    if name.startswith("E0.") or name.startswith("E1."):
        return ScheduledEnergyMPC(belief, goal, u0, schedule="fixed", eta_ref=float(name[1:]))
    kind = CONTROLLERS[name]
    if kind == "oracle":
        return ScheduledEnergyMPC(belief, goal, u0, schedule="fixed", eta_ref=optimum_eta(field_name))
    if kind == "flight":
        return ScheduledEnergyMPC(belief, goal, u0, schedule="flight", z0=Z0)
    if kind.startswith("altprice"):
        from experiments.shear.altitude_price import AltitudePriceEnergyMPC
        if kind == "altprice_flight":
            return AltitudePriceEnergyMPC(belief, goal, u0, schedule="flight", z0=Z0)
        return AltitudePriceEnergyMPC(belief, goal, u0, schedule="fixed", eta_ref=0.45)
    return FL[kind](belief, goal, u0)


def fly(spec, save=True):
    from experiments.run_case import error_model
    from experiments.shear.fields import case, field
    from flightlab import Simulator
    from flightlab.model import params as P, trim_state

    true = case(spec.field)
    belief = field(spec.field, spec.belief)
    s0, u0 = trim_state(P.V_C, Z0, 0.0)
    errors = None
    if spec.seed >= 0 and spec.scale > 0:
        errors = error_model(spec.scale, "both").sample(spec.seed, t_end=610.0)
    mpc = make_controller(spec.controller, belief, true.goal, u0, spec.field)
    sim = Simulator(true.forecast, errors, lag=(P.TAU_T, P.TAU_ALPHA))
    log = sim.run(mpc, s0, true.goal, u0=u0, t_end=600.0)
    log.ctrl = mpc.log()
    log.meta = {"spec": asdict(spec), "key": spec.key, "description": true.description}
    if save:
        log.save(spec.path)
    return log


def row_of(spec, log):
    from analysis.metrics import metrics
    from experiments.custom.study import breach_time
    from flightlab.model import params as P
    m = metrics(log)
    z, V = log.s[:, 1], log.s[:, 2]
    dt = log.t[1] - log.t[0]
    row = {**asdict(spec), "key": spec.key, **m}
    row["z max [m]"], row["z min [m]"] = float(z.max()), float(z.min())
    row["z mean [m]"] = float(np.mean(z))
    row["V mean [m/s]"] = float(np.mean(V))
    row["ground speed mean [m/s]"] = float(log.s[-1, 0] / log.t[-1])
    row["time near V_min [s]"] = float(np.sum(V[1:] < P.V_MIN + 0.5) * dt)
    row["breach time [s]"] = breach_time(log)
    row["clean"] = bool(log.reached and row["breach time [s]"] <= BREACH_TOL)
    c = log.ctrl
    if c:
        row["iterations mean"] = float(np.mean(c["iterations"]))
        row["iterations max"] = int(np.max(c["iterations"]))
        if "eta_ref" in c:
            row["eta_ref mean"] = float(np.mean(np.asarray(c["eta_ref"], float)))
    return row


def optimum_row(spec, o):
    from flightlab.model import params as P
    s, t = np.asarray(o["s"]), np.asarray(o["t"])
    return {**asdict(spec), "key": spec.key, "reached goal": bool(o["ok"]),
            "end": "goal" if o["ok"] else "not converged", "time [s]": float(t[-1]),
            "battery energy [J]": float(o["E_b"]), "stored energy change [J]": float(o["stored"]),
            "fair energy [J]": float(o["E_b"]) - float(o["stored"]) / P.ETA_REF,
            "final altitude error [m]": float(s[-1, 1] - Z0), "min airspeed [m/s]": float(s[:, 2].min()),
            "z max [m]": float(s[:, 1].max()), "z min [m]": float(s[:, 1].min()),
            "z mean [m]": float(np.sum(0.5 * (s[1:, 1] + s[:-1, 1]) * np.diff(s[:, 0]))
                                / (s[-1, 0] - s[0, 0])),
            "V mean [m/s]": float(np.mean(s[:, 2])),
            "ground speed mean [m/s]": float((s[-1, 0] - s[0, 0]) / t[-1]),
            "breach time [s]": 0.0, "clean": bool(o["ok"]), "eta_ref mean": optimum_eta(spec.field)}


def one(args):
    spec, fresh = args
    try:
        if spec.controller == "optimum":
            from experiments.custom.optimum import trip_optimum
            from experiments.shear.fields import case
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
    except Exception as err:                      # report and keep going
        return {**asdict(spec), "key": spec.key, "end": f"error: {err}", "clean": False}


def run(groups, workers, fresh=False):
    todo = specs(groups)
    first = [s for s in todo if s.controller == "optimum"]
    rows = []
    if first:
        print(f"{len(first)} trip optima", flush=True)
        with Pool(min(workers, len(first))) as pool:
            rows += pool.map(one, [(s, fresh) for s in first])
    todo = [s for s in todo if s.controller != "optimum"]
    print(f"{len(todo)} flights, {sum(not s.path.exists() for s in todo)} to fly", flush=True)
    with Pool(workers) as pool:
        for i, r in enumerate(pool.imap_unordered(one, [(s, fresh) for s in todo]), 1):
            rows.append(r)
            if i % 10 == 0 or i == len(todo):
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
    ap.add_argument("--groups", nargs="+", default=["perfect", "eta", "errors", "belief", "altprice"])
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
