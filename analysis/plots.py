"""
Plots of one flight (every controller on the same axes, against distance flown) and of the
forecast-error sweep.

    python -m analysis.plots run results/runs/headwind/Baseline_wind_optimized__perfect.npz results/runs/headwind/energy__perfect.npz
    python -m analysis.plots sweep results/sweep.csv

From Python:
    from analysis.plots import plot_run, plot_sweep
    plot_run({"Baseline_wind_optimized": log_b, "energy": log_e}, case, "results/figures/headwind.png")
"""
import csv
import sys
from collections import defaultdict
from pathlib import Path

import matplotlib
import numpy as np

from flightlab.model import params as P
from flightlab.model.dynamics import mech_energy

# Categorical slots, fixed order (validated palette): controller -> color follows the controller.
COLORS = {"Baseline_zero_wind_optimized": "#2a78d6", "energy": "#eb6834", "Baseline_wind_optimized": "#1baf7a",
          "Baseline_forecast_wind_optimized": "#6250d6"}
EXTRA = ["#e34948", "#008300", "#e87ba4"]
INK, MUTED, GRID = "#0b0b0b", "#52514e", "#e4e3df"


def color(name, i=0):
    return COLORS.get(name, EXTRA[i % len(EXTRA)])


def _style(ax):
    ax.grid(True, color=GRID, lw=0.6)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(MUTED)
    ax.tick_params(colors=MUTED, labelsize=9)
    ax.yaxis.label.set_color(INK)
    ax.xaxis.label.set_color(INK)


def fair_energy_curve(log, eta_ref=P.ETA_REF):
    """Battery energy so far, corrected for stored energy gained since the start [J]."""
    E = mech_energy(log.s[:, 1], log.s[:, 2])
    return log.E_b - (E - E[0]) / eta_ref


def plot_run(logs, case=None, out=None):
    """logs: {controller: Log}. case: the Case (for its title and goal). Returns the figure."""
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(5, 2, figsize=(12, 13), sharex=True)
    axs = axs.ravel()
    panels = ["Altitude [m]", "Airspeed [m/s]", "Throttle (actual) [-]", "Angle of attack (actual) [deg]",
              "Battery power [W]", "Fair energy used so far [kJ]", "Horizontal wind felt [m/s]",
              "Vertical wind felt [m/s]", "lambda (energy MPC) [J/m]", "MPC solve time [ms]"]
    for ax, title in zip(axs, panels):
        _style(ax)
        ax.set_title(title, fontsize=10, color=INK, loc="left")
    goal = next(iter(logs.values())).goal

    # reference lines (muted)
    xs = np.linspace(0, goal[0], 200)
    cone = P.R_G / 2 + P.CONE_SLOPE * (goal[0] - xs)
    axs[0].plot(xs, goal[1] + cone, ls=":", color=MUTED, lw=1)
    axs[0].plot(xs, goal[1] - cone, ls=":", color=MUTED, lw=1)
    axs[0].add_patch(matplotlib.patches.Circle(goal, P.R_G, fill=False, ec=MUTED, lw=1))
    axs[0].annotate("goal", goal, xytext=(-30, 18), textcoords="offset points", color=MUTED, fontsize=9)
    axs[0].annotate("goal cone", (xs[20], goal[1] + cone[20]), xytext=(4, 4), textcoords="offset points",
                    color=MUTED, fontsize=9)
    axs[1].axhline(P.V_MIN, ls=":", color=MUTED, lw=1)
    axs[1].annotate("V_min", (0, P.V_MIN), xytext=(2, -12), textcoords="offset points", color=MUTED, fontsize=9)

    ends = []                                       # (fair energy, x) at the end of each flight
    for i, (name, log) in enumerate(logs.items()):
        c, x = color(name, i), log.s[:, 0]
        kw = dict(color=c, lw=2, label=name)
        axs[0].plot(x, log.s[:, 1], **kw)
        axs[1].plot(x, log.s[:, 2], **kw)
        axs[2].plot(x, log.u_act[:, 0], **kw)
        axs[3].plot(x, np.rad2deg(log.u_act[:, 1]), **kw)
        axs[4].plot(x[1:], log.P_b[1:], **kw)
        fe = fair_energy_curve(log) / 1e3
        axs[5].plot(x, fe, **kw)
        ends.append((fe[-1], x[-1]))
        axs[6].plot(x, log.w[:, 0], **kw)
        axs[7].plot(x, log.w[:, 1], **kw)
        c_log = log.ctrl
        if c_log:
            k = np.clip(np.searchsorted(log.t, c_log["t"]), 0, len(x) - 1)
            if "V_ref" in c_log:
                axs[1].plot(x[k], c_log["V_ref"], color=c, lw=1, ls="--", label=f"{name} speed reference")
            if "lambda" in c_log:
                axs[8].plot(x[k], c_log["lambda"], **kw)
            axs[9].plot(x[k], 1e3 * np.asarray(c_log["solve_time"]), color=c, lw=1, label=name)
    # end labels, nudged apart so they don't overlap
    span = max(e for e, _ in ends) - min(0.0, min(e for e, _ in ends)) or 1.0
    placed = []
    for e, xe in sorted(ends):
        y = max(e, placed[-1] + 0.06 * span) if placed else e
        placed.append(y)
        axs[5].annotate(f"{e:.1f} kJ", (xe, e), xytext=(xe + 0.01 * goal[0], y), textcoords="data",
                        color=INK, fontsize=9, va="center", annotation_clip=False)
    axs[8].axhline(P.LAMBDA_0, ls=":", color=MUTED, lw=1)
    axs[8].annotate("still-air best range", (0, P.LAMBDA_0), xytext=(2, 4), textcoords="offset points",
                    color=MUTED, fontsize=9)
    axs[1].legend(fontsize=8, frameon=False, loc="upper right")
    for ax in axs[-2:]:
        ax.set_xlabel("Distance flown x [m]")
    handles, labels = axs[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper right", ncol=len(labels), frameon=False, fontsize=10)
    title = case.description if case is not None else ""
    meta = next(iter(logs.values())).meta
    if meta.get("error_scale"):
        title += f"   (forecast errors: {meta['error_kind']} x{meta['error_scale']:g}, seed {meta['seed']})"
    elif meta:
        title += "   (perfect forecast)"
    fig.suptitle(title, x=0.01, ha="left", fontsize=12, color=INK)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    if out:
        Path(out).parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(out, dpi=130)
    return fig


def read_sweep(path):
    with open(path, newline="") as fh:
        return list(csv.DictReader(fh))


def savings(rows, base="Baseline_wind_optimized"):
    """{(case, kind): {scale: [saving % per seed]}}, paired by seed, energy vs `base` fair energy."""
    fair = {}
    for r in rows:
        key = (r["case"], r["error_kind"], float(r["error_scale"]), int(r["seed"]))
        fair.setdefault(key, {})[r["controller"]] = float(r["fair energy [J]"])
    out = defaultdict(lambda: defaultdict(list))
    for (case, kind, scale, seed), d in fair.items():
        if base in d and "energy" in d:
            out[(case, kind)][scale].append(100 * (d[base] - d["energy"]) / d[base])
    # error-free runs (scale 0) belong to every kind
    for (case, kind), d in list(out.items()):
        for k2 in {k for c, k in out if c == case}:
            if 0.0 in out.get((case, kind), {}) and 0.0 not in out[(case, k2)]:
                out[(case, k2)][0.0] = out[(case, kind)][0.0]
    return out


def plot_sweep(csv_path, out=None, base="Baseline_wind_optimized"):
    """Fair energy saved by the energy MPC over the baseline versus forecast-error size, per case.
    Dots are seeds; the line is the mean."""
    import matplotlib.pyplot as plt
    rows = read_sweep(csv_path)
    sv = savings(rows, base)
    cases = list(dict.fromkeys(c for c, _ in sv))
    kinds = list(dict.fromkeys(k for _, k in sv))
    n = len(cases)
    cols = min(3, n)
    fig, axs = plt.subplots(int(np.ceil(n / cols)), cols, figsize=(4.2 * cols, 3.4 * np.ceil(n / cols)),
                            squeeze=False, sharey=True)
    kind_colors = {k: c for k, c in zip(kinds, [COLORS["energy"], COLORS["Baseline_forecast_wind_optimized"], EXTRA[0]])}
    for ax, case in zip(axs.ravel(), cases):
        _style(ax)
        ax.axhline(0, color=MUTED, lw=1)
        for kind in kinds:
            d = sv.get((case, kind), {})
            sc = sorted(d)
            if not sc:
                continue
            mean = [np.mean(d[s]) for s in sc]
            for s in sc:
                ax.scatter([s] * len(d[s]), d[s], s=12, color=kind_colors[kind], alpha=0.45, lw=0)
            ax.plot(sc, mean, color=kind_colors[kind], lw=2, marker="o", ms=5, label=f"{kind} errors")
        ax.set_title(case, fontsize=10, color=INK, loc="left")
        ax.set_xlabel("Forecast error size (x default)", fontsize=9)
    for ax in axs[:, 0]:
        ax.set_ylabel("Fair energy saved [%]", fontsize=9)
    for ax in axs.ravel()[n:]:
        ax.set_visible(False)
    if len(kinds) > 1:
        h, l = axs.ravel()[0].get_legend_handles_labels()
        fig.legend(h, l, loc="upper right", ncol=len(kinds), frameon=False)
    fig.suptitle(f"Energy MPC vs {base}: fair energy saved (dots = seeds, line = mean)",
                 x=0.01, ha="left", fontsize=12, color=INK)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    if out:
        Path(out).parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(out, dpi=130)
    return fig


def main(argv=None):
    matplotlib.use("Agg")
    argv = sys.argv[1:] if argv is None else argv
    if not argv or argv[0] not in ("run", "sweep"):
        print(__doc__)
        return
    if argv[0] == "sweep":
        path = argv[1] if len(argv) > 1 else "results/sweep.csv"
        out = Path("results/figures/sweep.png")
        plot_sweep(path, out)
    else:
        from flightlab.simulator import Log
        from flightlab.wind import cases
        logs = {}
        for p in argv[1:]:
            log = Log.load(p)
            logs[log.meta.get("controller", Path(p).stem)] = log
        meta = next(iter(logs.values())).meta
        case = cases.get(meta["case"], **meta.get("case_kwargs", {})) if "case" in meta else None
        out = Path("results/figures") / (Path(argv[1]).parent.name + "__" + Path(argv[1]).stem.split("__")[-1] + ".png")
        plot_run(logs, case, out)
    print("saved", out)


if __name__ == "__main__":
    main()
