"""Q4: does the plane still reach the goal when the goal is 30 m above or below the start altitude?
Each case x goal_dz in {+30, -30} m x {perfect forecast, errors kind "both" scale 1.0 seeds 1-3} x both
controllers.  The headline is how many flights reach the goal within limits; savings are reported
per (case, goal_dz, forecast), never pooling perfect-forecast and forecast-error flights.

    python -m experiments.open_questions.q4_goal [--quick] [--workers 8] [--fresh]

--quick: headwind only, t_end=QUICK_T_END, perfect forecast and seed 1.
"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analysis.plots import _style, color, INK, MUTED
from experiments.open_questions.common import (CASES, QUICK_T_END, ROOT, SEEDS, Flight, clean_savings,
                                               failed, load_log, parser, run_all, write_table)

OUT = ROOT / "q4"
GOAL_DZ = (30.0, -30.0)


def flights(quick=False):
    cases = ("headwind",) if quick else CASES
    t_end = QUICK_T_END if quick else Flight.t_end
    seeds = (None, 1) if quick else (None,) + tuple(SEEDS[:3])
    out = []
    for case in cases:
        for dz in GOAL_DZ:
            for seed in seeds:
                for ctrl in ("baseline", "energy"):
                    out.append(Flight(case=case, controller=ctrl, seed=seed, kind="both", scale=1.0,
                                      t_end=t_end, case_kwargs=(("goal_dz", dz),)))
    return out


def forecast_label(row):
    return "perfect" if row["seed"] is None or row["scale"] == 0 else "error"


def _flight_of(row):
    return Flight(case=row["case"], controller=row["controller"], seed=row["seed"],
                  scale=row["scale"], kind=row["kind"], tau=row["tau"], lag=row["lag"],
                  t_end=row["t_end"], case_kwargs=tuple(sorted(row["case_kwargs"].items())),
                  controller_kwargs=tuple(sorted(row["controller_kwargs"].items())))


def reach_counts(rows):
    """{(case, goal_dz, forecast, controller): (flights that reached the goal within limits, flights)}"""
    out = {}
    for r in rows:
        k = (r["case"], r["goal_dz"], r["forecast"], r["controller"])
        ok, n = out.get(k, (0, 0))
        out[k] = (ok + (not failed(r)), n + 1)
    return out


def plot_altitude(rows, path):
    cases = [c for c in CASES if any(r["case"] == c for r in rows)]
    fig, axes = plt.subplots(len(cases), len(GOAL_DZ), figsize=(5.2 * len(GOAL_DZ), 3.0 * len(cases)),
                             squeeze=False, sharex=True)
    for i, case in enumerate(cases):
        for j, dz in enumerate(GOAL_DZ):
            ax = axes[i][j]
            _style(ax)
            for r in rows:
                if r["case"] != case or r["goal_dz"] != dz or r["error"]:
                    continue
                log = load_log(_flight_of(r))
                perfect = r["forecast"] == "perfect"
                ax.plot(log.s[:, 0], log.s[:, 1], color=color(r["controller"]),
                        lw=1.6 if perfect else 0.7, alpha=1.0 if perfect else 0.6,
                        label=r["controller"] if perfect else None)
                ax.plot(*log.goal, "k*", ms=8)
            ax.set_title(f"{case.replace('_', ' ')}, goal {dz:+.0f} m", color=INK, fontsize=10)
            if j == 0:
                ax.set_ylabel("altitude [m]", color=MUTED)
            if i == len(cases) - 1:
                ax.set_xlabel("x [m]", color=MUTED)
    axes[0][0].legend(frameon=False, fontsize=8)
    fig.text(0.99, 0.005, "thick: perfect forecast; thin: error seeds; star: goal",
             ha="right", fontsize=7, color=MUTED)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main(argv=None):
    args = parser(__doc__).parse_args(argv)
    rows = run_all(flights(args.quick), args.workers, args.fresh)
    for r in rows:
        r["goal_dz"] = r["case_kwargs"]["goal_dz"]
        r["forecast"] = forecast_label(r)
    write_table(rows, OUT / "table.csv")
    sav = clean_savings(rows, ("case", "goal_dz", "forecast"))
    write_table(sav, OUT / "savings.csv")
    print("reached goal within limits (flights ok / flights):")
    for (case, dz, fc, ctrl), (ok, n) in sorted(reach_counts(rows).items()):
        print(f"{case:10s} dz {dz:+4.0f} {fc:8s} {ctrl:9s} {ok}/{n}")
    for s in sav:
        print(f"{s['case']:10s} dz {s['goal_dz']:+4.0f} {s['forecast']:8s} pairs {s['pairs clean']:2d}  "
              f"saving {s['mean saving [%]']:6.2f} %  baseline fails {s['baseline failures']}  "
              f"energy fails {s['energy failures']}")
    plot_altitude(rows, OUT / "altitude.png")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
