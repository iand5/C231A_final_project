"""Q6: how does the energy saving change as the wind forecast gets worse?  Core wind cases: error kind
{scale, added, both} x error scale {0.5, 1, 2} x seeds 1-5, plus a perfect forecast (scale 0, seed
None), plus tau in {10, 120} s for kind "both", scale 1 (tau = 30 is in the main grid).  Still air flies kind
"added" only (scaling a zero forecast changes nothing), plus the tau flights.  The extra cases fly the perfect
forecast and kind "both", scale 1, seeds 1-5.  All three controllers throughout.  Savings are grouped
by (case, case_kwargs, kind, scale, tau), so the perfect forecast is never pooled with forecast error,
and are reported against each baseline.  failures_by_tolerance.csv counts, per (case, controller),
the forecast-error flights (seed given, scale > 0; perfect flights left out) that miss the goal, error, or breach a limit for longer than 0.5, 1 or 2 s.

    python -m experiments.open_questions.q6_forecast_error [--quick] [--workers 8] [--fresh]

Top-up: after the main grid, every forecast-error group (scale > 0) with fewer than MIN_PAIRS clean pairs
against either baseline flies seeds TOPUP_SEEDS as well, for all three controllers, so its mean rests on
more flights.  The top-up is one round; a group can still end thin if most flights in it fail.

--quick: headwind only, t_end=QUICK_T_END, seed 1, scales {0, 1}, kinds {scale, both}, tau {30, 120}; no top-up.
"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analysis.plots import _style, color, INK, MUTED
from experiments.open_questions.common import (BASELINES, CONTROLLERS, CORE_CASES, EXTRA_CASES, QUICK_T_END,
                                               ROOT, SEEDS, Flight, Kwargs, case_set, case_title,
                                               parser, run_all, savings_all, write_table)

OUT = ROOT / "q6"
KINDS = ("scale", "added", "both")
SCALES = (0.5, 1.0, 2.0)
TAUS = (10.0, 30.0, 120.0)
TOLERANCES = (0.5, 1.0, 2.0)
GROUP = ("case", "case_kwargs", "kind", "scale", "tau")
MIN_PAIRS = 4                      # a mean over fewer clean pairs than this gets the top-up seeds
TOPUP_SEEDS = tuple(range(6, 16))
KIND_COLOR = {"scale": "#4c78a8", "added": "#f58518", "both": "#54a24b"}


def flights(quick=False):
    t_end = QUICK_T_END if quick else Flight.t_end
    seeds = (1,) if quick else SEEDS
    scales = (1.0,) if quick else SCALES
    kinds = ("scale", "both") if quick else KINDS
    taus = (30.0, 120.0) if quick else TAUS
    out = []
    for case, ck in case_set(quick, extras=True):
        extra = (case, ck) in EXTRA_CASES
        for ctrl in CONTROLLERS:
            one = dict(case=case, case_kwargs=ck, controller=ctrl, t_end=t_end)
            # perfect forecast: its own group (scale 0, no seed)
            out.append(Flight(seed=None, kind="scale", scale=0.0, **one))
            if extra:
                out += [Flight(seed=seed, kind="both", scale=1.0, **one) for seed in SEEDS]
                continue
            for kind in ("added",) if case == "still_air" else kinds:   # scaling zero wind is a no-op
                for scale in scales:
                    for seed in seeds:
                        out.append(Flight(seed=seed, kind=kind, scale=scale, **one))
            for tau in taus:
                if tau == 30.0:
                    continue            # already in the main grid (kind both, scale 1)
                for seed in seeds:
                    out.append(Flight(seed=seed, kind="both", scale=1.0, tau=tau, **one))
    return out


def thin_groups(sav, min_pairs=MIN_PAIRS):
    """GROUP keys of forecast-error groups (scale > 0) with fewer than min_pairs clean pairs against
    either baseline, each once, in a stable order."""
    keys = {tuple(s[g] for g in GROUP) for s in sav if s["scale"] > 0 and s["pairs clean"] < min_pairs}
    return sorted(keys, key=str)


def topup_flights(groups, seeds=TOPUP_SEEDS, t_end=Flight.t_end):
    """All three controllers x seeds for each (case, case_kwargs, kind, scale, tau) group."""
    return [Flight(case=case, case_kwargs=tuple(sorted(dict(ck).items())), controller=ctrl, seed=seed,
                   kind=kind, scale=scale, tau=tau, t_end=t_end)
            for case, ck, kind, scale, tau in groups for ctrl in CONTROLLERS for seed in seeds]


def failures_by_tolerance(rows, tolerances=TOLERANCES):
    """Forecast-error flights only, per (case, case_kwargs, controller, tolerance): flights that
    failed.  A flight fails at tolerance T if it has an error, missed the goal, or its longest limit breach exceeds T seconds."""
    groups = {}
    for r in rows:
        if r["seed"] is None or not r["scale"] > 0:     # perfect forecast: not counted
            continue
        k = (r["case"], tuple(sorted(dict(r.get("case_kwargs") or {}).items())), r["controller"])
        groups.setdefault(k, []).append(r)
    out = []
    for (case, ck, ctrl), rs in groups.items():
        for tol in tolerances:
            bad = sum(bool(r.get("error") or not r["reached goal"]
                           or r["longest limit breach [s]"] > tol) for r in rs)
            out.append({"case": case, "case_kwargs": Kwargs(ck), "controller": ctrl,
                        "tolerance [s]": tol, "failures": bad, "flights": len(rs)})
    return out


def _fails(s):
    return f"{s['baseline failures']}/{s['energy failures']}"


def _panel_points(sav, case, kind, vs):
    """Rows of one kind for the scale axis, with the perfect point (scale 0) prepended."""
    mine = [s for s in sav if s["case"] == case and not s["case_kwargs"] and s["vs"] == vs
            and s["tau"] == 30.0]
    perfect = [s for s in mine if s["scale"] == 0]
    err = sorted((s for s in mine if s["kind"] == kind and s["scale"] > 0), key=lambda s: s["scale"])
    return perfect[:1] + err, perfect[0] if perfect else None


def _annotate(ax, x, y, s, row=0):
    if s["baseline failures"] or s["energy failures"]:
        ax.annotate(f"fail B/E {_fails(s)}", (x, y if np.isfinite(y) else 0), textcoords="offset points",
                    xytext=(0, 6 + 8 * row), ha="center", fontsize=6.5, color=INK)


def _dots(ax, x, s, c, dx=0.0):
    v = list(s["savings per seed"].values())
    ax.plot([x + dx] * len(v), v, "o", color=c, ms=3, alpha=0.45, lw=0)


def _core(sav):
    return [c for c in CORE_CASES if any(s["case"] == c and not s["case_kwargs"] for s in sav)]


def plot_error(sav, path):
    cases = _core(sav)
    fig, axes = plt.subplots(len(BASELINES), len(cases), figsize=(4.8 * len(cases), 3.9 * len(BASELINES)),
                             squeeze=False)
    for row, vs in zip(axes, BASELINES):
        for ax, case in zip(row, cases):
            _style(ax)
            for i, kind in enumerate(KINDS):
                pts, perfect = _panel_points(sav, case, kind, vs)
                if not [p for p in pts if p["scale"] > 0]:
                    continue
                nb = sum(p["baseline failures"] for p in pts if p["scale"] > 0)
                ne = sum(p["energy failures"] for p in pts if p["scale"] > 0)
                ax.plot([p["scale"] for p in pts], [p["mean saving [%]"] for p in pts], "-o",
                        color=KIND_COLOR[kind], lw=1.5, ms=4, label=f"{kind} (fails B/E {nb}/{ne})")
                for p in pts:
                    _dots(ax, p["scale"], p, KIND_COLOR[kind], dx=(i - 1) * 0.03)
                    if p["scale"] > 0:
                        _annotate(ax, p["scale"] + (i - 1) * 0.03, p["mean saving [%]"], p, row=i)
            ax.axhline(0, color=MUTED, lw=0.6)
            pf = _panel_points(sav, case, "scale", vs)[1]
            ttl = f"{case_title(case)}  vs {vs.replace('Baseline_', '')}"
            if pf is not None:
                ttl += f"\n(perfect: fails B/E {_fails(pf)})"
                _annotate(ax, 0, pf["mean saving [%]"], pf)
            ax.set_title(ttl, color=INK, fontsize=8)
            ax.set_xlabel("forecast error scale (0 = perfect)", color=MUTED)
            ax.set_xticks([0] + list(SCALES))
            ax.legend(frameon=False, fontsize=7, loc="best")
        row[0].set_ylabel("energy saving [%]", color=MUTED)
    fig.text(0.99, 0.005, "line: mean over clean pairs; dots: seeds; B/E = baseline/energy flights failed",
             ha="right", fontsize=7, color=MUTED)
    fig.tight_layout(rect=(0, 0.02, 1, 1))
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_tau(sav, path):
    cases = _core(sav)
    fig, axes = plt.subplots(len(BASELINES), len(cases), figsize=(4.4 * len(cases), 3.6 * len(BASELINES)),
                             squeeze=False)
    for row, vs in zip(axes, BASELINES):
        for ax, case in zip(row, cases):
            _style(ax)
            pts = sorted((s for s in sav if s["case"] == case and not s["case_kwargs"]
                          and s["vs"] == vs and s["scale"] == 1.0
                          and (s["kind"] == "both" or (case == "still_air" and s["kind"] == "added"))),
                         key=lambda s: s["tau"])
            pos = {p["tau"]: i for i, p in enumerate(pts)}
            ax.plot(range(len(pts)), [p["mean saving [%]"] for p in pts], "-o", color=color("energy"),
                    lw=1.5, ms=4)
            for p in pts:
                _dots(ax, pos[p["tau"]], p, color("energy"))
                _annotate(ax, pos[p["tau"]], p["mean saving [%]"], p)
            ax.set_xticks(range(len(pts)), [f"{p['tau']:g}" for p in pts])
            ax.axhline(0, color=MUTED, lw=0.6)
            nb, ne = sum(p["baseline failures"] for p in pts), sum(p["energy failures"] for p in pts)
            ax.set_title(f"{case_title(case)}  vs {vs.replace('Baseline_', '')}  (fails B/E {nb}/{ne})",
                         color=INK, fontsize=8)
            ax.set_xlabel("forecast error time constant tau [s]", color=MUTED)
        row[0].set_ylabel("energy saving [%]", color=MUTED)
    fig.text(0.99, 0.005, "kind both, scale 1; line: mean over clean pairs; dots: seeds",
             ha="right", fontsize=7, color=MUTED)
    fig.tight_layout(rect=(0, 0.02, 1, 1))
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main(argv=None):
    args = parser(__doc__).parse_args(argv)
    rows = run_all(flights(args.quick), args.workers, args.fresh)
    thin = [] if args.quick else thin_groups(savings_all(rows, GROUP))
    if thin:
        print(f"top-up: {len(thin)} groups with < {MIN_PAIRS} clean pairs get seeds "
              f"{TOPUP_SEEDS[0]}-{TOPUP_SEEDS[-1]}", flush=True)
        rows += run_all(topup_flights(thin), args.workers, args.fresh)
    write_table(rows, OUT / "table.csv")
    write_table(failures_by_tolerance(rows), OUT / "failures_by_tolerance.csv")
    sav = savings_all(rows, GROUP)
    write_table(sav, OUT / "savings.csv")
    key = lambda s: (s["case"], str(s["case_kwargs"]), s["vs"], s["kind"], s["scale"], s["tau"])
    for s in sorted(sav, key=key):
        print(f"{case_title(s['case'], tuple(s['case_kwargs'].items())):14s} vs {s['vs']:28s} "
              f"{s['kind']:6s} scale {s['scale']:3.1f} tau {s['tau']:5.0f}  pairs {s['pairs clean']:2d}  "
              f"saving {s['mean saving [%]']:6.2f} %  baseline fails {s['baseline failures']}  "
              f"energy fails {s['energy failures']}")
    plot_error(sav, OUT / "saving_vs_error.png")
    plot_tau(sav, OUT / "saving_vs_tau.png")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
