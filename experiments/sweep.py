"""
Test case 7: the forecast-error sweep. Flies every (case, error kind, error size, seed, controller)
combination, in parallel, and writes one row of metrics per flight to results/sweep.csv.
Flights already saved in results/runs/ are reused, so an interrupted sweep picks up where it stopped.

    python -m experiments.sweep                                   # defaults below
    python -m experiments.sweep --cases headwind rising_air --scales 0 1 2 --seeds 3 --workers 6
    python -m experiments.sweep --kinds scale added               # scale and added errors separately

Then plot: python -m analysis.plots sweep results/sweep.csv
"""
import argparse
import csv
import itertools
import os
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

from energy_mpc.mpc import CONTROLLERS, DEFAULT_CONTROLLERS

DEFAULT_CASES = ["still_air", "headwind", "tailwind", "rising_air", "sinking_air", "goal_altitude"]


def _one(job):
    """Fly (or load) one flight and return its metrics row. Runs in a worker process."""
    from analysis.metrics import metrics
    from energy_mpc.simulator import Log
    from experiments.run_case import fly, run_path
    case, kind, scale, seed, ctrl, lag = job
    seed_ = None if scale == 0 else seed
    path = run_path(case, ctrl, seed_, scale, kind, lag)
    log = Log.load(path) if path.exists() else fly(case, ctrl, seed_, scale, kind, lag)
    row = {"case": case, "error_kind": kind, "error_scale": scale, "seed": seed, "controller": ctrl,
           "lag": lag}
    row.update(metrics(log))
    return row


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cases", nargs="+", default=DEFAULT_CASES)
    ap.add_argument("--kinds", nargs="+", default=["both"], choices=["both", "scale", "added"])
    ap.add_argument("--scales", nargs="+", type=float, default=[0.0, 0.5, 1.0, 1.5, 2.0])
    ap.add_argument("--seeds", type=int, default=5, help="seeds 0..n-1 for each error size > 0")
    ap.add_argument("--controllers", nargs="+", default=DEFAULT_CONTROLLERS,
                    choices=list(CONTROLLERS))
    ap.add_argument("--no-lag", action="store_true")
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("--out", default="results/sweep.csv")
    a = ap.parse_args(argv)

    jobs = []
    for case, kind, scale, ctrl in itertools.product(a.cases, a.kinds, a.scales, a.controllers):
        for seed in ([0] if scale == 0 else range(a.seeds)):
            jobs.append((case, kind, scale, seed, ctrl, not a.no_lag))
    jobs = list(dict.fromkeys(jobs))               # scale 0 is the same for every kind
    print(f"{len(jobs)} flights on {a.workers} workers", flush=True)

    rows = []
    with ProcessPoolExecutor(a.workers) as ex:
        futs = {ex.submit(_one, j): j for j in jobs}
        for i, f in enumerate(as_completed(futs), 1):
            j = futs[f]
            try:
                rows.append(f.result())
                r = rows[-1]
                print(f"[{i}/{len(jobs)}] {j[0]} {j[1]}{j[2]:g} seed{j[3]} {j[4]}: "
                      f"{r['fair energy [J]']:.0f} J, {r['end']}", flush=True)
            except Exception as err:               # keep going; report at the end
                print(f"[{i}/{len(jobs)}] {j} FAILED: {err}", flush=True)

    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(out, "w", newline="") as fh:
        w = csv.DictWriter(fh, keys)
        w.writeheader()
        w.writerows(sorted(rows, key=lambda r: (r["case"], r["error_kind"], r["error_scale"],
                                                r["seed"], r["controller"])))
    print("wrote", out)


if __name__ == "__main__":
    main()
