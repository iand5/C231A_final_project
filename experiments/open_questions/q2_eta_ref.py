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
from experiments.open_questions.common import (CASES, QUICK_T_END, ROOT, Flight, clean_savings,
                                               load_log, parser, run_all, write_table)

OUT = ROOT / "q2"
ETAS = (0.35, 0.45, 0.6)


def flights(quick=False):
    cases = ("headwind",) if quick else CASES
    t_end = QUICK_T_END if quick else Flight.t_end
    out = []
    for case in cases:
        base = dict(case=case, seed=None, t_end=t_end)
        out.append(Flight(controller="baseline", **base))
        for v in ETAS:
            out.append(Flight(controller="energy", variant=f"eta {v}",
                              controller_kwargs=(("eta_ref", v),), **base))
    return out


def _flight_of(row):
    return Flight(case=row["case"], controller=row["controller"], seed=row["seed"],
                  scale=row["scale"], kind=row["kind"], tau=row["tau"], lag=row["lag"],
                  t_end=row["t_end"], controller_kwargs=tuple(sorted(row["controller_kwargs"].items())),
                  case_kwargs=tuple(sorted(row["case_kwargs"].items())))


def add_columns(rows):
    for r in rows:
        if r["error"]:
            continue
        log = load_log(_flight_of(r))
        r["max |z - z_G| [m]"] = float(np.max(np.abs(log.s[:, 1] - log.goal[1])))
        eta = r["controller_kwargs"].get("eta_ref")
        r["fair energy at own eta [J]"] = (metrics(log, eta_ref=eta)["fair energy [J]"]
                                           if eta is not None else r["fair energy [J]"])


def plot_altitude(rows, path):
    cases = [c for c in CASES if any(r["case"] == c for r in rows)]
    fig, axes = plt.subplots(1, len(cases), figsize=(4.6 * len(cases), 3.6), squeeze=False)
    for ax, case in zip(axes[0], cases):
        _style(ax)
        for i, r in enumerate(r for r in rows if r["case"] == case and not r["error"]):
            log = load_log(_flight_of(r))
            name = r["variant"] or "baseline"
            ax.plot(log.s[:, 0], log.s[:, 1], lw=1.4, label=name,
                    color=color("baseline") if r["controller"] == "baseline" else color(name, i))
        ax.plot([log.goal[0]], [log.goal[1]], "k*", ms=8)
        ax.set_title(case.replace("_", " "), color=INK, fontsize=10)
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
    sav = clean_savings(rows, ("case",))
    write_table(sav, OUT / "savings.csv")
    for s in sav:
        print(f"{s['case']:10s} {s['variant']:9s} pairs {s['pairs clean']:2d}  "
              f"saving {s['mean saving [%]']:6.2f} %  baseline fails {s['baseline failures']}  "
              f"energy fails {s['energy failures']}")
    plot_altitude(rows, OUT / "altitude.png")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
