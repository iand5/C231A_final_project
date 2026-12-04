"""Q2: how sensitive is the energy MPC to its exchange rate eta_ref (default 0.45)?  Perfect forecast,
eta_ref in {0.35, 0.45, 0.6}.  The headline fair energy stays priced at 0.45 for every flight; a second
column reprices each flight at its own eta_ref.

    python -m experiments.open_questions.q2_eta_ref [--quick] [--workers 8] [--fresh]
"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analysis.metrics import metrics
from analysis.plots import _style, color, INK, MUTED
from experiments.open_questions.common import (BASELINES, CORE_CASES, ENERGY, QUICK_T_END, ROOT, Flight,
                                               case_set, case_title, load_log, parser, run_all,
                                               savings_all, write_table)

OUT = ROOT / "q2"
ETAS = (0.35, 0.45, 0.6)


def flights(quick=False):
    t_end = QUICK_T_END if quick else Flight.t_end
    out = []
    for case, ck in case_set(quick):
        base = dict(case=case, case_kwargs=ck, seed=None, t_end=t_end)
        out += [Flight(controller=b, **base) for b in BASELINES]
        for v in ETAS:
            out.append(Flight(controller=ENERGY, variant=f"eta {v}",
                              controller_kwargs=(("eta_ref", v),), **base))
    return out


def add_columns(rows):
    for r in rows:
        if r["error"]:
            continue
        log = load_log(Flight.from_row(r))
        r["max |z - z_G| [m]"] = float(np.max(np.abs(log.s[:, 1] - log.goal[1])))
        eta = r["controller_kwargs"].get("eta_ref")
        r["fair energy at own eta [J]"] = (metrics(log, eta_ref=eta)["fair energy [J]"]
                                           if eta is not None else r["fair energy [J]"])


def plot_altitude(rows, path):
    cases = [c for c in CORE_CASES if any(r["case"] == c for r in rows)]
    fig, axes = plt.subplots(1, len(cases), figsize=(4.6 * len(cases), 3.6), squeeze=False)
    for ax, case in zip(axes[0], cases):
        _style(ax)
        for i, r in enumerate(r for r in rows if r["case"] == case and not r["error"]):
            log = load_log(Flight.from_row(r))
            name = r["variant"] or r["controller"]
            ax.plot(log.s[:, 0], log.s[:, 1], lw=1.4, label=name,
                    color=color(r["controller"]) if r["controller"] != ENERGY else color(name, i))
        ax.plot([log.goal[0]], [log.goal[1]], "k*", ms=8)
        ax.set_title(case_title(case), color=INK, fontsize=10)
        ax.set_xlabel("x [m]", color=MUTED)
    axes[0][0].set_ylabel("altitude [m]", color=MUTED)
    axes[0][0].legend(frameon=False, fontsize=8)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main(argv=None):
    args = parser(__doc__).parse_args(argv)
    rows = run_all(flights(args.quick), args.workers, args.fresh)
    add_columns(rows)
    write_table(rows, OUT / "table.csv")
    sav = savings_all(rows, ("case",))
    write_table(sav, OUT / "savings.csv")
    for s in sav:
        print(f"{s['case']:14s} {s['variant']:9s} vs {s['vs']:28s} pairs {s['pairs clean']:2d}  "
              f"saving {s['mean saving [%]']:6.2f} %  baseline fails {s['baseline failures']}  "
              f"energy fails {s['energy failures']}")
    plot_altitude(rows, OUT / "altitude.png")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
