"""Q7: is the flight stable, with and without actuator lag?  Perfect forecast, each case x lag on/off
x both controllers.  Besides the usual metrics, each flight gets three numbers over the second half
of its own flight time (t >= t_end_of_flight / 2, so a flight that ends at the goal is split at its
own midpoint):

    "std V, 2nd half [m/s]"       standard deviation of airspeed V
    "std z, 2nd half [m]"         standard deviation of altitude z
    "V oscillations, 2nd half"    number of sign changes of (V - its second-half mean), counted with a
                                  hysteresis band of OSC_BAND = 0.05 m/s: a change only counts once V
                                  has moved beyond +-band on the other side, so small chatter is ignored.

    python -m experiments.open_questions.q7_stability [--quick] [--workers 8] [--fresh]

--quick: headwind only, t_end=QUICK_T_END, lag on and off.
"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analysis.plots import _style, color, INK, MUTED
from experiments.open_questions.common import (CASES, QUICK_T_END, ROOT, Flight, clean_savings,
                                               load_log, parser, run_all, write_table)

OUT = ROOT / "q7"
OSC_BAND = 0.05


def flights(quick=False):
    cases = ("headwind",) if quick else CASES
    t_end = QUICK_T_END if quick else Flight.t_end
    return [Flight(case=case, controller=ctrl, seed=None, lag=lag, t_end=t_end)
            for case in cases for lag in (True, False) for ctrl in ("baseline", "energy")]


def _count_crossings(x, band):
    state, n = 0, 0
    for v in x:
        s = 1 if v > band else -1 if v < -band else 0
        if s and state and s != state:
            n += 1
        if s:
            state = s
    return n


def second_half_stats(log):
    t = np.asarray(log.t, float)
    h = t >= t[-1] / 2
    V = np.asarray(log.s[h, 2], float)
    z = np.asarray(log.s[h, 1], float)
    return {"std V, 2nd half [m/s]": float(np.std(V)), "std z, 2nd half [m]": float(np.std(z)),
            "V oscillations, 2nd half": _count_crossings(V - V.mean(), OSC_BAND)}


def _flight_of(row):
    return Flight(case=row["case"], controller=row["controller"], seed=row["seed"],
                  scale=row["scale"], kind=row["kind"], tau=row["tau"], lag=row["lag"],
                  t_end=row["t_end"])


def plot_stability(rows, path):
    cases = [c for c in CASES if any(r["case"] == c for r in rows)]
    fig, axes = plt.subplots(2, len(cases), figsize=(4.8 * len(cases), 5.6), squeeze=False, sharex="col")
    for j, case in enumerate(cases):
        for ax in axes[:, j]:
            _style(ax)
        for r in rows:
            if r["case"] != case or r["error"]:
                continue
            log = load_log(_flight_of(r))
            kw = dict(color=color(r["controller"]), ls="-" if r["lag"] else "--", lw=1.2,
                      label=f"{r['controller']}, lag {'on' if r['lag'] else 'off'}")
            axes[0][j].plot(log.t, log.s[:, 2], **kw)
            axes[1][j].plot(log.t, log.s[:, 1], **kw)
        axes[0][j].set_title(case.replace("_", " "), color=INK, fontsize=10)
        axes[1][j].set_xlabel("time [s]", color=MUTED)
    axes[0][0].set_ylabel("airspeed V [m/s]", color=MUTED)
    axes[1][0].set_ylabel("altitude z [m]", color=MUTED)
    axes[0][0].legend(frameon=False, fontsize=7)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main(argv=None):
    args = parser(__doc__).parse_args(argv)
    rows = run_all(flights(args.quick), args.workers, args.fresh)
    for r in rows:
        if not r["error"]:
            r.update(second_half_stats(load_log(_flight_of(r))))
    write_table(rows, OUT / "table.csv")
    sav = clean_savings(rows, ("case", "lag"))
    write_table(sav, OUT / "savings.csv")
    for r in rows:
        if r["error"]:
            print(f"{r['case']:10s} {r['controller']:9s} lag {r['lag']!s:5s} ERROR {r['error']}")
            continue
        print(f"{r['case']:10s} {r['controller']:9s} lag {r['lag']!s:5s} "
              f"std V {r['std V, 2nd half [m/s]']:.3f}  std z {r['std z, 2nd half [m]']:.2f}  "
              f"osc {r['V oscillations, 2nd half']:3d}  reached {r['reached goal']}  "
              f"within limits {r['within limits']}")
    for s in sav:
        print(f"{s['case']:10s} lag {s['lag']!s:5s} pairs {s['pairs clean']:2d}  "
              f"saving {s['mean saving [%]']:6.2f} %  baseline fails {s['baseline failures']}  "
              f"energy fails {s['energy failures']}")
    plot_stability(rows, OUT / "stability.png")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
