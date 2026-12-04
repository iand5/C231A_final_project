"""Q1: does the lambda update work?  The updating energy MPC against lambda held fixed at the
still-air value (5.11), at the forecast-wind table value, and at an oracle value from the wind each
flight actually met (scale-error flights only).  Core cases fly both baselines and the energy variants,
perfect forecast and scale-error seeds 1-5 (still air: perfect only); the extra cases fly the perfect
forecast with all three controllers.

    python -m experiments.open_questions.q1_lambda [--quick] [--workers 8] [--fresh]
"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analysis.plots import _style, color, INK, MUTED
from experiments.open_questions.common import (BASELINES, CORE_CASES, ENERGY, QUICK_T_END, ROOT, SEEDS,
                                               Flight, case_set, case_title, forecast_wind, load_log,
                                               parser, run_all, savings_all, table_lambda, write_table)
from experiments.open_questions.common import EXTRA_CASES as EXTRA

OUT = ROOT / "q1"
LAM_STILL = 5.11


def _kw(**kw):
    return tuple(sorted(kw.items()))


def flights(quick=False):
    t_end = QUICK_T_END if quick else Flight.t_end
    out = []
    for case, ck in case_set(quick, extras=True):
        extra = (case, ck) in EXTRA
        seeds = (1,) if quick else SEEDS
        settings = [None] + ([] if case == "still_air" or extra else list(seeds))
        lam = _kw(update_lambda=False, lam0=table_lambda(*forecast_wind(case, ck)))
        for seed in settings:
            base = dict(case=case, case_kwargs=ck, seed=seed, kind="scale", scale=1.0, t_end=t_end)
            out += [Flight(controller=b, **base) for b in BASELINES]
            out.append(Flight(controller=ENERGY, variant="updating", **base))
            if not extra:
                out.append(Flight(controller=ENERGY, variant="fixed 5.11",
                                  controller_kwargs=_kw(update_lambda=False, lam0=LAM_STILL), **base))
                out.append(Flight(controller=ENERGY, variant="fixed forecast",
                                  controller_kwargs=lam, **base))
    return out


def forecast_label(row):
    """Perfect forecast and forecast error are separate conditions; never pool them."""
    return "perfect" if row["seed"] is None or row["scale"] == 0 else "scale error"


def oracle_lambda(row):
    """Table lambda at the time-averaged true wind (wx, wz) the flight met."""
    w = np.asarray(load_log(Flight.from_row(row)).w, float)
    return table_lambda(float(np.mean(w[:, 0])), float(np.mean(w[:, 1])))


def oracle_flights(rows):
    """One energy flight per updating scale-error flight, lambda fixed at its oracle value."""
    out = []
    for r in rows:
        if (r["controller"] != ENERGY or r["variant"] != "updating" or r["seed"] is None
                or r["case"] == "still_air" or r.get("error")):
            continue
        out.append(Flight(case=r["case"], case_kwargs=tuple(sorted(dict(r.get("case_kwargs") or {}).items())),
                          controller=ENERGY, seed=r["seed"], scale=r["scale"], kind=r["kind"],
                          tau=r["tau"], lag=r["lag"], t_end=r["t_end"], variant="oracle",
                          controller_kwargs=_kw(update_lambda=False, lam0=oracle_lambda(r))))
    return out


def plot_lambda(rows, path):
    cases = [c for c in CORE_CASES if any(r["case"] == c and not r["case_kwargs"] for r in rows)]
    fig, axes = plt.subplots(1, len(cases), figsize=(4.6 * len(cases), 3.6), squeeze=False)
    core = [r for r in rows if not r["case_kwargs"] and not r["error"]]
    for ax, case in zip(axes[0], cases):
        _style(ax)
        for r in (r for r in core if r["case"] == case and r["variant"] == "updating"):
            c = load_log(Flight.from_row(r)).ctrl or {}
            if "lambda" not in c or "t" not in c:
                continue
            perfect = r["seed"] is None
            ax.plot(np.asarray(c["t"], float), np.asarray(c["lambda"], float),
                    color=color(ENERGY) if perfect else "#eb683466",
                    lw=1.6 if perfect else 0.8, label="perfect" if perfect else None)
        ax.axhline(table_lambda(*forecast_wind(case)), color=INK, ls="--", lw=1.0,
                   label="forecast table value")
        orc = [r["controller_kwargs"]["lam0"] for r in core
               if r["case"] == case and r["variant"] == "oracle"]
        if orc:
            ax.axhline(min(orc), color=MUTED, ls="--", lw=0.8, label="oracle range")
            ax.axhline(max(orc), color=MUTED, ls="--", lw=0.8)
        ax.set_title(case_title(case), color=INK, fontsize=10)
        ax.set_xlabel("time [s]", color=MUTED)
    axes[0][0].set_ylabel("lambda [J/m]", color=MUTED)
    axes[0][0].legend(frameon=False, fontsize=8)
    fig.text(0.99, 0.01, "thin lines: scale-error seeds; dashed grey: min and max oracle value",
             ha="right", fontsize=7, color=MUTED)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main(argv=None):
    args = parser(__doc__).parse_args(argv)
    rows = run_all(flights(args.quick), args.workers, args.fresh)
    rows += run_all(oracle_flights(rows), args.workers, args.fresh)
    for r in rows:
        r["forecast"] = forecast_label(r)
    write_table(rows, OUT / "table.csv")
    sav = savings_all(rows, ("case", "case_kwargs", "forecast"))
    write_table(sav, OUT / "savings.csv")
    for s in sav:
        print(f"{case_title(s['case'], s['case_kwargs']):14s} {s['forecast']:11s} {s['variant']:15s} "
              f"vs {s['vs']:28s} pairs {s['pairs clean']:2d}  saving {s['mean saving [%]']:6.2f} %  "
              f"baseline fails {s['baseline failures']}  energy fails {s['energy failures']}")
    plot_lambda(rows, OUT / "lambda.png")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
