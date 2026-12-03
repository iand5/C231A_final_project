"""Q6: how does the energy saving change as the wind forecast gets worse?  Each case x error kind
{scale, added, both} x error scale {0.5, 1, 2} x seeds 1-5 x both controllers, plus a perfect forecast
(scale 0, seed None) per case, plus tau in {10, 120} s for kind "both", scale 1 (tau = 30 is in the main
grid).  Still air has no scale-only flights: scaling a zero forecast changes nothing.  Savings are
grouped by (case, kind, scale, tau), so the perfect forecast is never pooled with forecast error.

    python -m experiments.open_questions.q6_forecast_error [--quick] [--workers 8] [--fresh]

--quick: headwind only, t_end=QUICK_T_END, seed 1, scales {0, 1}, kinds {scale, both}, tau {30, 120}.
"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analysis.plots import _style, color, INK, MUTED
from experiments.open_questions.common import (CASES, QUICK_T_END, ROOT, SEEDS, Flight, clean_savings,
                                               parser, run_all, write_table)

OUT = ROOT / "q6"
KINDS = ("scale", "added", "both")
SCALES = (0.5, 1.0, 2.0)
TAUS = (10.0, 30.0, 120.0)
GROUP = ("case", "kind", "scale", "tau")
KIND_COLOR = {"scale": "#4c78a8", "added": "#f58518", "both": "#54a24b"}


def flights(quick=False):
    cases = ("headwind",) if quick else CASES
    t_end = QUICK_T_END if quick else Flight.t_end
    seeds = (1,) if quick else SEEDS
    scales = (1.0,) if quick else SCALES
    kinds = ("scale", "both") if quick else KINDS
    taus = (30.0, 120.0) if quick else TAUS
    out = []
    for case in cases:
        for ctrl in ("baseline", "energy"):
            # perfect forecast: its own group (scale 0, no seed)
            out.append(Flight(case=case, controller=ctrl, seed=None, kind="scale", scale=0.0,
                              t_end=t_end))
            for kind in kinds:
                if case == "still_air" and kind == "scale":
                    continue
                for scale in scales:
                    for seed in seeds:
                        out.append(Flight(case=case, controller=ctrl, seed=seed, kind=kind,
                                          scale=scale, t_end=t_end))
            for tau in taus:
                if tau == 30.0:
                    continue            # already in the main grid (kind both, scale 1)
                for seed in seeds:
                    out.append(Flight(case=case, controller=ctrl, seed=seed, kind="both", scale=1.0,
                                      tau=tau, t_end=t_end))
    return out


def _fails(s):
    return f"{s['baseline failures']}/{s['energy failures']}"


def _panel_points(sav, case, kind):
    """Rows of one kind for the scale axis, with the perfect point (scale 0) prepended."""
    perfect = [s for s in sav if s["case"] == case and s["scale"] == 0 and s["tau"] == 30.0]
    err = sorted((s for s in sav if s["case"] == case and s["kind"] == kind and s["scale"] > 0
                  and s["tau"] == 30.0), key=lambda s: s["scale"])
    return perfect[:1] + err, perfect[0] if perfect else None


def _annotate(ax, x, y, s, row=0):
    if s["baseline failures"] or s["energy failures"]:
        ax.annotate(f"fail B/E {_fails(s)}", (x, y if np.isfinite(y) else 0), textcoords="offset points",
                    xytext=(0, 6 + 8 * row), ha="center", fontsize=6.5, color=INK)


def _dots(ax, x, s, c, dx=0.0):
    v = list(s["savings per seed"].values())
    ax.plot([x + dx] * len(v), v, "o", color=c, ms=3, alpha=0.45, lw=0)


def plot_error(sav, path):
    cases = [c for c in CASES if any(s["case"] == c for s in sav)]
    fig, axes = plt.subplots(1, len(cases), figsize=(4.8 * len(cases), 3.9), squeeze=False)
    for ax, case in zip(axes[0], cases):
        _style(ax)
        for i, kind in enumerate(KINDS):
            pts, perfect = _panel_points(sav, case, kind)
            if not [p for p in pts if p["scale"] > 0]:
                continue
            nb = sum(p["baseline failures"] for p in pts if p["scale"] > 0)
            ne = sum(p["energy failures"] for p in pts if p["scale"] > 0)
            xs = [p["scale"] for p in pts]
            ax.plot(xs, [p["mean saving [%]"] for p in pts], "-o", color=KIND_COLOR[kind], lw=1.5,
                    ms=4, label=f"{kind} (fails B/E {nb}/{ne})")
            for p in pts:
                _dots(ax, p["scale"], p, KIND_COLOR[kind], dx=(i - 1) * 0.03)
                if p["scale"] > 0:
                    _annotate(ax, p["scale"] + (i - 1) * 0.03, p["mean saving [%]"], p, row=i)
        ax.axhline(0, color=MUTED, lw=0.6)
        pf = _panel_points(sav, case, "scale")[1]
        ttl = case.replace("_", " ")
        if pf is not None:
            ttl += f"  (perfect: fails B/E {_fails(pf)})"
            _annotate(ax, 0, pf["mean saving [%]"], pf)
        ax.set_title(ttl, color=INK, fontsize=9)
        ax.set_xlabel("forecast error scale (0 = perfect)", color=MUTED)
        ax.set_xticks([0] + list(SCALES))
        ax.legend(frameon=False, fontsize=7, loc="best")
    axes[0][0].set_ylabel("energy saving vs baseline [%]", color=MUTED)
    fig.text(0.99, 0.005, "line: mean over clean pairs; dots: seeds; B/E = baseline/energy flights failed",
             ha="right", fontsize=7, color=MUTED)
    fig.tight_layout(rect=(0, 0.02, 1, 1))
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_tau(sav, path):
    rows = [s for s in sav if s["kind"] == "both" and s["scale"] == 1.0]
    cases = [c for c in CASES if any(s["case"] == c for s in rows)]
    fig, axes = plt.subplots(1, len(cases), figsize=(4.4 * len(cases), 3.6), squeeze=False)
    for ax, case in zip(axes[0], cases):
        _style(ax)
        pts = sorted((s for s in rows if s["case"] == case), key=lambda s: s["tau"])
        taus = [p["tau"] for p in pts]
        pos = {t: i for i, t in enumerate(taus)}
        ax.plot(range(len(pts)), [p["mean saving [%]"] for p in pts], "-o", color=color("energy"),
                lw=1.5, ms=4)
        for p in pts:
            _dots(ax, pos[p["tau"]], p, color("energy"))
            _annotate(ax, pos[p["tau"]], p["mean saving [%]"], p)
        ax.set_xticks(range(len(pts)), [f"{t:g}" for t in taus])
        ax.axhline(0, color=MUTED, lw=0.6)
        nb, ne = sum(p["baseline failures"] for p in pts), sum(p["energy failures"] for p in pts)
        ax.set_title(f"{case.replace('_', ' ')}  (fails B/E {nb}/{ne})", color=INK, fontsize=9)
        ax.set_xlabel("forecast error time constant tau [s]", color=MUTED)
    axes[0][0].set_ylabel("energy saving vs baseline [%]", color=MUTED)
    fig.text(0.99, 0.005, "kind both, scale 1; line: mean over clean pairs; dots: seeds",
             ha="right", fontsize=7, color=MUTED)
    fig.tight_layout(rect=(0, 0.02, 1, 1))
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main(argv=None):
    args = parser(__doc__).parse_args(argv)
    rows = run_all(flights(args.quick), args.workers, args.fresh)
    write_table(rows, OUT / "table.csv")
    sav = clean_savings(rows, GROUP)
    write_table(sav, OUT / "savings.csv")
    for s in sorted(sav, key=lambda s: (s["case"], s["kind"], s["scale"], s["tau"])):
        print(f"{s['case']:10s} {s['kind']:6s} scale {s['scale']:3.1f} tau {s['tau']:5.0f}  "
              f"pairs {s['pairs clean']:2d}  saving {s['mean saving [%]']:6.2f} %  "
              f"baseline fails {s['baseline failures']}  energy fails {s['energy failures']}")
    plot_error(sav, OUT / "saving_vs_error.png")
    plot_tau(sav, OUT / "saving_vs_tau.png")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
