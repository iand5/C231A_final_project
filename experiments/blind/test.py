"""
Test the trained no-forecast MPC on winds it was not trained on, with a 2D animation of each flight.

    python -m experiments.blind.test                  # flights, tables, animations
    python -m experiments.blind.test --no-animations
    python -m experiments.blind.test --only rising_air custom_street

Winds: the test set (the team's cases, goal 50 m above and below, the five custom winds) and the
random validation winds. Each is flown by:
    trained     no-forecast MPC with reports/blind/theta.json
    untrained   no-forecast MPC with the energy MPC's own numbers (the forecast simply taken away)
    forecast    the energy MPC that sees the whole wind field (flightlab EnergyMPC, unchanged)
    WO          the measured-wind baseline
and compared with the optimal route (trip optimum).

Writes reports/blind/test_summary.csv, reports/blind/tables.md and reports/blind/animations/<wind>.mp4
(side view: optimal route and the three MPCs flying it, fair energy below). Flights are cached in
results/blind/runs/.
"""
import argparse
import csv
import json
import os
from multiprocessing import Pool
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from . import winds

ROOT = Path(__file__).resolve().parents[2]
OUT, RUNS = ROOT / "reports" / "blind", ROOT / "results" / "blind" / "runs"
CONTROLLERS = ("trained", "untrained", "forecast", "WO")
LABEL = {"optimum": "Optimal route", "trained": "No forecast, trained",
         "untrained": "No forecast, untrained", "forecast": "Energy MPC with forecast"}
COLOR = {"Optimal route": "#0b0b0b", "No forecast, trained": "#2a78d6",
         "No forecast, untrained": "#e87ba4", "Energy MPC with forecast": "#eb6834"}


def theta():
    return json.loads((OUT / "theta.json").read_text())


def flight(sc, ctrl, fresh=False):
    from flightlab.simulator import Log
    from . import run
    path = RUNS / f"{sc['name']}__{ctrl}.npz"
    th = theta() if ctrl == "trained" else {}
    if path.exists() and not fresh:
        log = Log.load(path)
        if log.meta.get("theta", {}) == th:
            return log
    kind = {"trained": "blind", "untrained": "blind", "forecast": "energy", "WO": "WO"}[ctrl]
    log = run.fly(sc, kind, th)
    log.save(path)
    return log


def _row(args):
    sc, ctrl, group, fresh = args
    from . import run
    s = run.score(flight(sc, ctrl, fresh), winds.optimum(sc))
    return {"group": group, "wind": sc["name"], "controller": ctrl, **s}


def optimum_log(sc):
    """The trip optimum as a Log, so the animation can fly it next to the controllers."""
    from flightlab.simulator import Log
    o = winds.optimum(sc)
    n = len(o["t"])
    u = np.vstack([o["u"], o["u"][-1:]])
    Pb = np.append(o["P_b"], o["P_b"][-1])
    E = np.concatenate([[0.0], np.cumsum(o["P_b"] * np.diff(o["t"]))])
    E *= float(o["E_b"]) / E[-1] if E[-1] > 0 else 1.0
    return Log(o["t"], o["s"], u, u, np.zeros((n, 2)), np.zeros((n, 4)), Pb, E,
               goal=winds.goal(sc), end="goal")


def _animate(sc):
    import matplotlib
    matplotlib.use("Agg")
    from analysis.animate import animate
    logs = {LABEL["optimum"]: optimum_log(sc)}
    logs.update({LABEL[c]: flight(sc, c) for c in ("trained", "untrained", "forecast")})
    title = sc["name"] if "pieces" not in sc else f"{sc['name']}: {winds.describe(sc)}"
    case = SimpleNamespace(forecast=winds.field(sc), description=title + ".")
    out = OUT / "animations" / f"{sc['name']}.mp4"
    animate(logs, case, out, speed=8.0, fps=15, dpi=90, colors=COLOR, wind_label="vertical wind [m/s]")
    return str(out)


def tables(rows):
    by = {(r["wind"], r["controller"]): r for r in rows}
    L = ["# No-forecast MPC: test results", "",
         "Fair energy above the optimal route [%] and RMS altitude distance from it [m]. "
         "`!` = not a clean flight (goal missed or a limit broken for more than 0.5 s).", ""]
    for g, title in (("test", "Test winds"), ("val", "Validation winds (random, never trained on)")):
        ws = [r["wind"] for r in rows if r["group"] == g and r["controller"] == "trained"]
        if not ws:
            continue
        L += [f"## {title}", "", "| wind | optimum [J] | " + " | ".join(f"{c} %" for c in CONTROLLERS)
              + " | " + " | ".join(f"{c} m" for c in CONTROLLERS) + " |",
              "|---|---|" + "---|" * (2 * len(CONTROLLERS))]
        cell = lambda r, k, f: f"{r[k]:{f}}" + ("" if r["clean"] else " !")
        for w in ws:
            L.append(f"| {w} | {by[w, 'trained']['optimum_J']:.0f} | "
                     + " | ".join(cell(by[w, c], "over_optimum_pct", "+.1f") for c in CONTROLLERS) + " | "
                     + " | ".join(f"{by[w, c]['rms_z']:.1f}" for c in CONTROLLERS) + " |")
        mean = lambda c, k: np.mean([by[w, c][k] for w in ws])
        L.append("| **mean** | | " + " | ".join(f"**{mean(c, 'over_optimum_pct'):+.1f}**" for c in CONTROLLERS)
                 + " | " + " | ".join(f"**{mean(c, 'rms_z'):.1f}**" for c in CONTROLLERS) + " |")
        L.append("| clean flights | | " + " | ".join(
            f"{sum(by[w, c]['clean'] for w in ws)} of {len(ws)}" for c in CONTROLLERS) + " | | | | |")
        L.append("")
    return "\n".join(L)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--only", nargs="*")
    ap.add_argument("--no-animations", action="store_true")
    ap.add_argument("--fresh", action="store_true")
    ap.add_argument("--workers", type=int, default=max(1, os.cpu_count() - 2))
    a = ap.parse_args(argv)
    sets = [("test", sc) for sc in winds.test_set()] + \
           [("val", sc) for sc in winds.val_set() if bool(winds.optimum(sc)["ok"])]
    if a.only:
        sets = [(g, sc) for g, sc in sets if sc["name"] in a.only]
    with Pool(a.workers) as pool:
        rows = pool.map(_row, [(sc, c, g, a.fresh) for g, sc in sets for c in CONTROLLERS], chunksize=1)
        OUT.mkdir(parents=True, exist_ok=True)
        if not a.only:
            with open(OUT / "test_summary.csv", "w", newline="") as fh:
                w = csv.DictWriter(fh, fieldnames=list(rows[0]))
                w.writeheader()
                w.writerows(rows)
            (OUT / "tables.md").write_text(tables(rows), encoding="utf-8")
        print(tables(rows))
        if not a.no_animations:
            for p in pool.map(_animate, [sc for g, sc in sets if g == "test"], chunksize=1):
                print("saved", p)


if __name__ == "__main__":
    main()
