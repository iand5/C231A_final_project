"""Q1: does the lambda update work?  The updating energy MPC against lambda held fixed at the
still-air value (5.11), at the forecast-wind value, and at an oracle value from the wind each flight
actually met (scale-error flights of headwind and tailwind only).

    python -m experiments.open_questions.q1_lambda [--quick] [--workers 8] [--fresh]
"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analysis.plots import _style, color, INK, MUTED
from energy_mpc.model.speed_to_fly import best_energy_per_meter
from experiments.open_questions.common import (CASES, FORECAST_WX, QUICK_T_END, ROOT, SEEDS, Flight,
                                               clean_savings, load_log, parser, run_all, write_table)

OUT = ROOT / "q1"
LAM_STILL = 5.11


def _lam(wx):
    return round(float(best_energy_per_meter(wx)), 3)


def _kw(**kw):
    return tuple(sorted(kw.items()))


def flights(quick=False):
    cases = ("headwind",) if quick else CASES
    t_end = QUICK_T_END if quick else Flight.t_end
    out = []
    for case in cases:
        seeds = (1,) if quick else SEEDS
        settings = [None] + ([] if case == "still_air" else list(seeds))
        for seed in settings:
            base = dict(case=case, seed=seed, kind="scale", scale=1.0, t_end=t_end)
            out.append(Flight(controller="baseline", **base))
            out.append(Flight(controller="energy", variant="updating", **base))
            out.append(Flight(controller="energy", variant="fixed 5.11",
                              controller_kwargs=_kw(update_lambda=False, lam0=LAM_STILL), **base))
            out.append(Flight(controller="energy", variant="fixed forecast",
                              controller_kwargs=_kw(update_lambda=False, lam0=_lam(FORECAST_WX[case])),
                              **base))
    return out


def _flight_of(row):
    return Flight(case=row["case"], controller=row["controller"], seed=row["seed"],
                  scale=row["scale"], kind=row["kind"], tau=row["tau"], lag=row["lag"],
                  t_end=row["t_end"])


def forecast_label(row):
    """Perfect forecast and forecast error are separate conditions; never pool them."""
    return "perfect" if row["seed"] is None or row["scale"] == 0 else "scale error"


def oracle_lambda(baseline_row):
    """Best lambda for the mean true wind of this flight (from its baseline log)."""
    return _lam(float(np.mean(load_log(_flight_of(baseline_row)).w[:, 0])))


def oracle_flights(baseline_rows, quick=False):
    out = []
    for r in baseline_rows:
        if (r["controller"] != "baseline" or r["seed"] is None or r["case"] == "still_air"
                or r.get("error")):
            continue
        out.append(Flight(case=r["case"], controller="energy", seed=r["seed"], scale=r["scale"],
                          kind=r["kind"], tau=r["tau"], lag=r["lag"], t_end=r["t_end"],
                          variant="oracle",
                          controller_kwargs=_kw(update_lambda=False, lam0=oracle_lambda(r))))
    return out


def plot_lambda(rows, path):
    cases = [c for c in CASES if any(r["case"] == c for r in rows)]
    fig, axes = plt.subplots(1, len(cases), figsize=(4.6 * len(cases), 3.6), squeeze=False)
    ens = [r for r in rows if r["variant"] == "updating" and not r["error"]]
    oracle = {(r["case"], r["seed"]): r["controller_kwargs"]["lam0"]
              for r in rows if r["variant"] == "oracle" and not r["error"]}
    for ax, case in zip(axes[0], cases):
        _style(ax)
        for r in (r for r in ens if r["case"] == case):
            log = load_log(_flight_of(r))
            c = log.ctrl or {}
            if "lambda" not in c or "t" not in c:
                continue
            perfect = r["seed"] is None
            ax.plot(np.asarray(c["t"], float), np.asarray(c["lambda"], float),
                    color=color("energy") if perfect else "#eb683466",
                    lw=1.6 if perfect else 0.8, label="perfect" if perfect else None)
            if not perfect and (case, r["seed"]) in oracle:
                ax.axhline(oracle[(case, r["seed"])], color=MUTED, ls=":", lw=0.7)
        ax.axhline(_lam(FORECAST_WX[case]), color=INK, ls="--", lw=1.0, label="forecast value")
        ax.set_title(case.replace("_", " "), color=INK, fontsize=10)
        ax.set_xlabel("time [s]", color=MUTED)
    axes[0][0].set_ylabel("lambda [J/m]", color=MUTED)
    axes[0][0].legend(frameon=False, fontsize=8)
    fig.text(0.99, 0.01, "thin lines: scale-error seeds; dotted: oracle value per seed",
             ha="right", fontsize=7, color=MUTED)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main(argv=None):
    args = parser(__doc__).parse_args(argv)
    rows = run_all(flights(args.quick), args.workers, args.fresh)
    base = [r for r in rows if r["controller"] == "baseline"]
    rows += run_all(oracle_flights(base, args.quick), args.workers, args.fresh)
    for r in rows:
        r["forecast"] = forecast_label(r)
    write_table(rows, OUT / "table.csv")
    sav = clean_savings(rows, ("case", "forecast"))
    write_table(sav, OUT / "savings.csv")
    for s in sav:
        print(f"{s['case']:10s} {s['forecast']:11s} {s['variant']:15s} pairs {s['pairs clean']:2d}  "
              f"saving {s['mean saving [%]']:6.2f} %  baseline fails {s['baseline failures']}  "
              f"energy fails {s['energy failures']}")
    plot_lambda(rows, OUT / "lambda.png")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
