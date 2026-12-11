"""
Winds for training and testing the no-forecast MPC, and the optimal route through each.

A scenario is a plain dict (so it can be sent to worker processes and saved as JSON):
    {"name", "pieces": [[kind, {args}], ...], "dz": goal altitude minus start altitude}

    random_scenario(rng)   one draw from the training family (below)
    train_set(), val_set() fixed random sets: TRAIN_SEED / VAL_SEED, never mixed
    test_set()             the winds the team studied (SCOPE cases, goal above/below, mixed, the five
                           custom winds): none of them is in the training family by construction
    optimum(sc)            trip optimum for the scenario (experiments.custom.optimum), cached

Training family: steady wind between a 6 m/s headwind and an 8 m/s tailwind; half the time it
changes along the route; 0 to 3 rising or sinking columns up to 3 m/s; sometimes the goal is up to
50 m above or below the start.
"""
import json
from pathlib import Path

import numpy as np

from flightlab.wind import cases
from flightlab.wind.forecast import Bump, RouteChange, Shear, Uniform, WindField

ROOT = Path(__file__).resolve().parents[2]
CACHE = ROOT / "results" / "blind" / "optimum"
KINDS = {"Uniform": Uniform, "Bump": Bump, "RouteChange": RouteChange, "Shear": Shear}
TRAIN_SEED, VAL_SEED = 231, 220
N_TRAIN, N_VAL = 20, 12
Z0 = cases.Z_CRUISE
HEAD_MAX, TAIL_MAX = 6.0, 8.0


def random_scenario(rng, name):
    r = lambda lo, hi: round(float(rng.uniform(lo, hi)), 2)
    wx = r(-HEAD_MAX, TAIL_MAX)
    pieces = [["Uniform", {"wx": wx}]]
    if rng.random() < 0.5:
        pieces.append(["RouteChange", {"x_c": r(300, 1200), "width": r(50, 150),
                                       "delta_wx": round(r(-HEAD_MAX, TAIL_MAX) - wx, 2)}])
    for _ in range(int(rng.choice([0, 1, 2, 3], p=[0.2, 0.4, 0.3, 0.1]))):
        s = r(0.5, 3.0) * (1 if rng.random() < 0.5 else -1)
        pieces.append(["Bump", {"x_c": r(150, 1350), "width": r(60, 200), "strength": s}])
    dz = r(-50, 50) if rng.random() < 0.3 else 0.0
    return {"name": name, "pieces": pieces, "dz": dz}


def _set(seed, n, prefix):
    rng = np.random.default_rng(seed)
    return [random_scenario(rng, f"{prefix}{i + 1:02d}") for i in range(n)]


def train_set():
    return _set(TRAIN_SEED, N_TRAIN, "train")


def val_set():
    return _set(VAL_SEED, N_VAL, "val")


def test_set():
    from experiments.custom import fields as cf
    out = [{"name": n, "case": n, "dz": 0.0} for n in
           ("still_air", "headwind", "tailwind", "rising_air", "sinking_air", "mixed")]
    out += [{"name": "goal_up50", "case": "still_air", "dz": 50.0},
            {"name": "goal_down50", "case": "still_air", "dz": -50.0}]
    out += [{"name": f"custom_{n}", "custom": n, "dz": 0.0} for n in cf.NAMES]
    return out


def field(sc):
    if "case" in sc:
        return cases.get(sc["case"]).forecast
    if "custom" in sc:
        from experiments.custom.fields import field as custom_field
        return custom_field(sc["custom"])
    return WindField(*(KINDS[k](**a) for k, a in sc["pieces"]))


def goal(sc):
    return (cases.ROUTE_LENGTH, Z0 + sc["dz"])


def describe(sc):
    if "pieces" not in sc:
        return sc["name"]
    out = []
    for k, a in sc["pieces"]:
        if k == "Uniform":
            out.append(f"wind {a['wx']:+.1f}")
        elif k == "RouteChange":
            out.append(f"{a['delta_wx']:+.1f} at {a['x_c']:.0f} m")
        elif k == "Bump":
            out.append(f"column {a['strength']:+.1f} at {a['x_c']:.0f} m")
    if sc["dz"]:
        out.append(f"goal {sc['dz']:+.0f} m")
    return ", ".join(out)


def optimum(sc, fresh=False):
    """Trip optimum as a dict of arrays (t, s, u, P_b, E_b, stored, ok), cached by scenario name."""
    path = CACHE / f"{sc['name']}.npz"
    if path.exists() and not fresh:
        d = np.load(path, allow_pickle=False)
        if str(d["spec"]) == json.dumps(sc, sort_keys=True):
            return {k: d[k] for k in d.files if k != "spec"}
    from experiments.custom.optimum import trip_optimum
    o = trip_optimum(field(sc), goal(sc), z0=Z0)
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, spec=np.array(json.dumps(sc, sort_keys=True)), **o)
    return {k: np.asarray(v) for k, v in o.items()}


def main():
    """Compute every optimum (in parallel) and list the sets."""
    from multiprocessing import Pool
    import os
    scs = train_set() + val_set() + test_set()
    with Pool(min(len(scs), max(1, os.cpu_count() - 2))) as pool:
        res = pool.map(optimum, scs)
    for sc, o in zip(scs, res):
        print(f"{sc['name']:18} ok={bool(o['ok'])!s:5} E={float(o['E_b']):7.0f} J  t={float(o['t'][-1]):6.1f} s  "
              f"z {o['s'][:, 1].min():5.1f}-{o['s'][:, 1].max():5.1f}  {describe(sc)}")


if __name__ == "__main__":
    main()
