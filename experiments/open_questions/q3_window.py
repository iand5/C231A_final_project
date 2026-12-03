"""Q3: does the horizon length matter?  Perfect forecast, N in {10, 20, 40} steps for both controllers;
each energy flight is paired with the baseline flown at the same N.  --quick uses N in {10, 20} only.

    python -m experiments.open_questions.q3_window [--quick] [--workers 8] [--fresh]
"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from analysis.plots import _style, color, INK, MUTED
from experiments.open_questions.common import (CASES, QUICK_T_END, ROOT, Flight, clean_savings,
                                               parser, run_all, write_table)

OUT = ROOT / "q3"
NS = (10, 20, 40)
QUICK_NS = (10, 20)


def flights(quick=False):
    cases = ("headwind",) if quick else CASES
    t_end = QUICK_T_END if quick else Flight.t_end
    out = []
    for case in cases:
        for n in (QUICK_NS if quick else NS):
            for ctrl in ("baseline", "energy"):
                out.append(Flight(case=case, controller=ctrl, seed=None, t_end=t_end,
                                  variant=f"N {n}", controller_kwargs=(("N", n),)))
    return out


def plot_window(rows, path):
    cases = [c for c in CASES if any(r["case"] == c for r in rows)]
    fig, axes = plt.subplots(2, len(cases), figsize=(4.6 * len(cases), 5.6), squeeze=False,
                             sharex=True)
    for j, case in enumerate(cases):
        for ax, key, lab in ((axes[0][j], "fair energy [J]", "fair energy [J]"),
                             (axes[1][j], "solve time max [ms]", "max solve time [ms]")):
            _style(ax)
            for ctrl in ("baseline", "energy"):
                pts = sorted((r["controller_kwargs"]["N"], r[key]) for r in rows
                             if r["case"] == case and r["controller"] == ctrl and not r["error"])
                if pts:
                    ax.plot(*zip(*pts), "o-", color=color(ctrl), lw=1.4, label=ctrl)
            ax.set_ylabel(lab, color=MUTED)
        axes[0][j].set_title(case.replace("_", " "), color=INK, fontsize=10)
        axes[1][j].set_xlabel("horizon N [steps]", color=MUTED)
    axes[0][0].legend(frameon=False, fontsize=8)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main(argv=None):
    args = parser(__doc__).parse_args(argv)
    rows = run_all(flights(args.quick), args.workers, args.fresh)
    write_table(rows, OUT / "table.csv")
    sav = clean_savings(rows, ("case", "variant"))
    write_table(sav, OUT / "savings.csv")
    for s in sav:
        print(f"{s['case']:10s} {s['variant']:6s} pairs {s['pairs clean']:2d}  "
              f"saving {s['mean saving [%]']:6.2f} %  baseline fails {s['baseline failures']}  "
              f"energy fails {s['energy failures']}")
    plot_window(rows, OUT / "window.png")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
