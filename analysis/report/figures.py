"""The six figures of the final report, from saved flights.

    python -m analysis.report.figures        # writes PDFs to reports/final_report_source/figures/

Needs, in this order (see the README):
  - the 13 main cases from experiments.main_pair in results/final_cases/ (Figs. 1-3)
  - python -m analysis.report.flights eta cone (Figs. 4 and 6)
  - the test-set scores in results/tuning/, which are in the repo (Fig. 5)
"""
import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analysis.report.flights import npz_path
from experiments.main_pair import get_case
from flightlab.model import params as P

OUT = Path("reports/final_report_source/figures")
CASES = Path("results/final_cases")
GOAL_RADIUS = 1.0      # m, as flown (the GOAL_R=1 of the main cases; params.py has a 20 m default)
BLUE, RED, GRAY = "#2a78d6", "#e34948", "#6b6b6b"
CONTROLLERS = {"ZWline": (BLUE, r"$\it{line}$ MPC", "-"), "EnergyVGf": (RED, r"$\it{energy}$ MPC", "-"),
               "optimum": ("#333333", "best possible", "--")}
plt.rcParams.update({"font.size": 8, "font.family": "serif", "axes.linewidth": 0.6, "lines.linewidth": 1.2,
                     "legend.fontsize": 6.8, "mathtext.fontset": "dejavuserif", "pdf.fonttype": 42})


def wind_background(fig, axes, case_name, zlim):
    """Color the altitude plot by the wind: horizontal if there is no vertical wind, else vertical."""
    ax = axes[0]
    xs, zs = np.linspace(-20, 1520, 220), np.linspace(*zlim, 80)
    WX, WZ = get_case(case_name).forecast.grid(xs, zs)
    if np.abs(WZ).max() < 0.05:
        W, cmap, lim, label = WX, "RdBu", np.abs(WX).max(), "horizontal wind [m/s] (+ tail)"
    else:
        W, cmap, lim, label = WZ, "BrBG", np.abs(WZ).max(), "vertical wind [m/s] (+ up)"
    pc = ax.pcolormesh(xs, zs, W, cmap=cmap, vmin=-lim, vmax=lim, alpha=0.45, shading="auto", rasterized=True)
    cb = fig.colorbar(pc, ax=list(axes), pad=0.015, fraction=0.04, aspect=30)
    cb.set_label(label, fontsize=6.5)
    cb.ax.tick_params(labelsize=6, length=2)
    cb.outline.set_linewidth(0.4)
    return xs, zs, WX, WZ


def finish(fig, axes, name):
    for a in axes:
        a.grid(lw=0.3, alpha=0.4)
    fig.align_ylabels(axes)
    fig.savefig(OUT / f"{name}.pdf", bbox_inches="tight", pad_inches=0.02)
    plt.close(fig)


def case_figure(case_name, name, zlim):
    """Figs. 1-3: path and battery used for the line MPC, the energy MPC and the trip optimum."""
    with open(CASES / "summary_final.csv") as fh:
        battery = {(r["case"], r["controller"]): float(r["battery energy [J]"]) for r in csv.DictReader(fh)}
    fig, (ax, ae) = plt.subplots(2, 1, figsize=(3.45, 2.6), sharex=True, gridspec_kw={"height_ratios": [1.6, 1]})
    xs, zs, WX, WZ = wind_background(fig, (ax, ae), case_name, zlim)
    if np.abs(WX).max() > 0.1:
        sx, sz = slice(8, None, 22), slice(6, None, 16)
        ax.quiver(xs[sx], zs[sz], WX[sz, sx], WZ[sz, sx], color=GRAY, alpha=0.6, width=0.004, scale=60)
    xc = np.linspace(0, 1500, 100)
    cone = GOAL_RADIUS / 2 + P.CONE_SLOPE * (1500 - xc)
    for side in (1, -1):
        ax.plot(xc, 100 + side * cone, ls=":", color=GRAY, lw=0.8)
    for n, (color, label, ls) in CONTROLLERS.items():
        d = np.load(CASES / "runs" / case_name / f"{n}.npz", allow_pickle=True)
        E = (np.concatenate([[0], np.cumsum(d["P_b"] * np.diff(d["t"]))]) if n == "optimum" else d["E_b"])
        lw = 1.0 if n == "optimum" else 1.4
        ax.plot(d["s"][:, 0], d["s"][:, 1], color=color, ls=ls, lw=lw, label=label)
        ae.plot(d["s"][:, 0], E / 1e3, color=color, ls=ls, lw=lw, label=f"{battery[case_name, n] / 1e3:.2f} kJ")
    ax.set(xlim=(-20, 1520), ylim=zlim, ylabel="altitude $z$ [m]")
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=3, frameon=False, columnspacing=1.0,
              handlelength=1.8, borderaxespad=0.2)
    ae.set(xlabel="distance $x$ [m]", ylabel="battery\nused [kJ]")
    lo, hi = ae.get_ylim()
    ae.set_ylim(min(lo, 0), hi + 0.5 * (hi - lo))
    ae.legend(loc="upper left", frameon=False, title="at the goal", title_fontsize=6.5, handlelength=1.6,
              labelspacing=0.15)
    finish(fig, [ax, ae], name)


def eta_figure():
    """Fig. 4: the mixed case with eta recomputed and with eta = 1."""
    fig, (ax, ae) = plt.subplots(2, 1, figsize=(3.45, 2.3), sharex=True, gridspec_kw={"height_ratios": [1.4, 1]})
    wind_background(fig, (ax, ae), "mixed", (50, 135))
    for variant, color, ls, label in (("eta1", GRAY, "--", r"without $\eta$ ($\eta=1$)"),
                                      ("base", RED, "-", r"with $\eta$")):
        d = np.load(npz_path("mixed|+0|-", "energy", variant))
        ax.plot(d["s"][:, 0], d["s"][:, 1], c=color, ls=ls, lw=1.4, label=label)
        ae.plot(d["s"][:, 0], d["E_b"] / 1e3, c=color, ls=ls, lw=1.4, label=f"{d['E_b'][-1] / 1e3:.2f} kJ")
    ax.set(xlim=(-20, 1520), ylim=(50, 135), ylabel="altitude $z$ [m]")
    ae.set(ylim=(0, 11), xlabel="distance $x$ [m]", ylabel="battery\nused [kJ]")
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1), ncol=2, frameon=False, borderaxespad=0.2)
    ae.legend(loc="upper left", frameon=False, title="at the goal", title_fontsize=6.5, labelspacing=0.15)
    finish(fig, [ax, ae], "eta_case")


def test_savings():
    """Battery saved against the line MPC on each test flight [%], sorted."""
    line = json.loads(Path("results/tuning/baseline_zero_test.json").read_text())
    with open("results/tuning/score_test_best.csv") as fh:
        return np.sort([100 * (1 - float(r["battery energy [J]"]) / line[r["flight"]]["battery energy [J]"])
                        for r in csv.DictReader(fh)])


def test_figure():
    """Fig. 5: one bar per test flight."""
    v = test_savings()
    fig, ax = plt.subplots(figsize=(3.45, 1.6))
    ax.bar(range(len(v)), v, width=0.85, color=[RED if x >= 0 else "#9a9a9a" for x in v])
    ax.axhline(0, color="k", lw=0.5)
    ax.axhline(v.mean(), color="k", lw=0.9, ls="--")
    ax.text(0, v.mean() + 1.5, f"average {v.mean():.1f}%", fontsize=7)
    ax.text(5.5, -10, f"worst flight −{abs(v[0]):.1f}%", fontsize=7, color="#555")
    ax.set(ylim=(-14, 70), xticks=[], xlabel="one bar per test flight, sorted",
           ylabel="battery saved vs.\n$\\it{line}$ MPC [%]")
    ax.grid(axis="y", lw=0.3, alpha=0.5)
    fig.tight_layout()
    fig.savefig(OUT / "test_savings.pdf")
    plt.close(fig)
    print(f"test set: battery saved mean {v.mean():.1f}%, median {np.median(v):.1f}%, best 3 {v[-3:].mean():.1f}%, "
          f"worst 3 {v[:3].mean():.1f}%, less battery on {(v > 0).sum()} of {len(v)}")


def cone_figure():
    """Fig. 6: thermal with the goal 50 m below, two alpha-smoothing weights."""
    fig, (ax, ag) = plt.subplots(2, 1, figsize=(3.45, 2.6), sharex=True)
    for variant, color, label in (("ralpha1", RED, r"$r_\alpha=2\times10^4$"),
                                  ("ralpha4", BLUE, r"$r_\alpha=8\times10^4$")):
        d = np.load(npz_path("rising_air|-50|-", "energy", variant))
        x = d["s"][:, 0]
        k = x > 750
        ax.plot(x[k], d["margin"][k], color=color, lw=1.0, label=label)
        ag.plot(x[k], np.degrees(d["s"][k, 3]), color=color, lw=1.0)
    ax.axhline(0, color="k", lw=0.5)
    ax.set(ylim=(-0.6, 3), ylabel="inside cone [m]")
    ax.legend(frameon=False, loc="upper right")
    ag.set(xlabel="distance $x$ [m]", ylabel=r"$\gamma$ [deg]")
    for a in (ax, ag):
        a.grid(lw=0.3, alpha=0.5)
    fig.align_ylabels([ax, ag])
    fig.tight_layout(h_pad=0.3)
    fig.savefig(OUT / "cone_damping.pdf")
    plt.close(fig)


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    case_figure("mixed", "mixed_case", (85, 145))
    case_figure("custom_street", "street_case", (85, 140))
    case_figure("shear_head6", "shear_case", (25, 115))
    eta_figure()
    test_figure()
    cone_figure()
    print("figures written to", OUT)
