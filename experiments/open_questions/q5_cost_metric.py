"""Q5: does the energy MPC's cost match the scoring metric?  Flies nothing: reads the tables written by
the Q1, Q2 and Q6 scripts (all three controllers, extra cases included) and their cached flight logs.  Per flight it reports
the Q1, Q2 and Q6 scripts (all three controllers, extras included) and their cached flight logs.  Per flight it reports
    battery energy, fair energy, and their difference (stored-energy credit) [J]
    final altitude error [m]
    "time near V_min [s]"             seconds with V < V_MIN + 0.5 m/s (row 0 skipped)
    "energy after plan passes goal [J]"  battery energy used after the first MPC step whose planned
                                      final x reaches x_G (0 if never; NaN if plan_S was not logged)

    python -m experiments.open_questions.q5_cost_metric [--quick]

Run q1_lambda, q2_*, q6_* first; missing tables are skipped.  --quick is accepted and ignored.
"""
import ast
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analysis.plots import _style, color, INK, MUTED
from experiments.open_questions.common import (CONTROLLERS, ROOT, Flight, case_title, load_log, parser,
                                               write_table)
from flightlab.model import params as P

OUT = ROOT / "q5"
SOURCES = {"q1": "q1_lambda", "q2": "q2_eta_ref", "q6": "q6_forecast_error"}


def time_near_vmin(log, margin=0.5):
    t = np.asarray(log.t, float)
    V = np.asarray(log.s[:, 2], float)
    dt = np.diff(t)
    return float(np.sum(dt[V[1:] < P.V_MIN + margin]))


def energy_after_plan_passes_goal(log):
    c = log.ctrl or {}
    if "plan_S" not in c or "t" not in c:
        return float("nan")
    plan_x = np.asarray(c["plan_S"], float)[:, -1, 0]
    hit = np.flatnonzero(plan_x >= log.goal[0])
    if hit.size == 0:
        return 0.0
    tk = float(np.asarray(c["t"], float)[hit[0]])
    i = int(np.argmin(np.abs(np.asarray(log.t, float) - tk)))
    return float(log.E_b[-1] - log.E_b[i])


def _kw(text):
    d = ast.literal_eval(text) if text not in ("", None) else {}
    return tuple(sorted(d.items()))


def _flight_of(row):
    """Flight for a CSV row: parse the strings, then rebuild with Flight.from_row."""
    seed = row["seed"]
    return Flight.from_row({
        "case": row["case"], "controller": row["controller"],
        "seed": None if seed in ("", None) else int(float(seed)),
        "scale": float(row["scale"]), "kind": row["kind"], "tau": float(row["tau"]),
        "lag": str(row["lag"]) == "True", "t_end": float(row["t_end"]),
        "case_kwargs": _kw(row.get("case_kwargs")),
        "controller_kwargs": _kw(row.get("controller_kwargs")),
        "variant": row.get("variant") or ""})


def read_table(name):
    import csv
    path = ROOT / name / "table.csv"
    if not path.exists():
        return None
    with open(path, newline="") as fh:
        return list(csv.DictReader(fh))


def analyse(source, rows):
    out = []
    for r in rows:
        if r.get("error"):
            continue
        f = _flight_of(r)
        if not f.path().exists():
            print(f"missing log for {source} {f.case} {f.label()}; skipped")
            continue
        log = load_log(f)
        bat, fair = float(r["battery energy [J]"]), float(r["fair energy [J]"])
        out.append({"source": source, "case": f.case, "case_kwargs": dict(f.case_kwargs),
                    "controller": f.controller,
                    "seed": "" if f.seed is None else f.seed, "scale": f.scale, "kind": f.kind,
                    "tau": f.tau, "variant": f.variant, "label": f.label(),
                    "battery energy [J]": bat, "fair energy [J]": fair,
                    "battery - fair [J]": bat - fair,
                    "final altitude error [m]": float(r["final altitude error [m]"]),
                    "time near V_min [s]": time_near_vmin(log),
                    "energy after plan passes goal [J]": energy_after_plan_passes_goal(log)})
    return out


def plot_scatter(rows, path):
    fig, ax = plt.subplots(figsize=(5.4, 5))
    _style(ax)
    for ctrl in CONTROLLERS:
        pts = [r for r in rows if r["controller"] == ctrl]
        if pts:
            ax.scatter([r["battery energy [J]"] for r in pts], [r["fair energy [J]"] for r in pts],
                       s=18, color=color(ctrl), alpha=0.75, label=ctrl)
    vals = [r[k] for r in rows for k in ("battery energy [J]", "fair energy [J]")]
    lim = [min(vals), max(vals)]
    ax.plot(lim, lim, color=MUTED, lw=0.8, ls="--", label="battery = fair")
    ax.set_xlabel("battery energy [J]", color=MUTED)
    ax.set_ylabel("fair energy [J]", color=MUTED)
    ax.legend(frameon=False, fontsize=8)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main(argv=None):
    parser(__doc__).parse_args(argv)
    rows = []
    found = 0
    for name in SOURCES:
        tab = read_table(name)
        if tab is None:
            print(f"{name}: no table; run: python -m experiments.open_questions.{SOURCES[name]} "
                  f"(table expected at {ROOT / name / 'table.csv'})")
            continue
        found += 1
        rows += analyse(name, tab)
    if not found:
        print("no source tables found")
        return 1
    if not rows:
        print("no flights to analyse")
        return 1
    write_table(rows, OUT / "table.csv")
    for r in rows:
        print(f"{r['source']} {case_title(r['case'], tuple(r['case_kwargs'].items())):14s} "
              f"{r['controller']:28s} seed {r['seed']!s:>2s} "
              f"scale {r['scale']:g} {r['kind']:5s} bat {r['battery energy [J]']:8.0f} "
              f"fair {r['fair energy [J]']:8.0f} diff {r['battery - fair [J]']:7.0f} "
              f"alt err {r['final altitude error [m]']:6.2f} near Vmin {r['time near V_min [s]']:5.1f} s "
              f"past goal {r['energy after plan passes goal [J]']:7.0f} J")
    plot_scatter(rows, OUT / "battery_vs_fair.png")
    print(f"wrote {OUT}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
