"""
Flight plots and videos of the wind-shear study (perfect forecast), from the cached runs.

    python -m experiments.shear.visuals                    # all six fields, plots and MP4s
    python -m experiments.shear.visuals head4 tail4 --gif  # some fields, GIF instead of MP4

For each field, in results/shear/visuals/ (not in git):
    <field>_wind.png     the wind: horizontal wind against altitude, and the field along the route
    <field>_flight.png   the 10-panel flight plot (analysis.plots.plot_run), trip optimum dashed gray
    <field>.mp4          side-view animation (analysis.animate), trip optimum dashed gray

Planes: ZW, WO, the energy MPC on main (eta_ref 0.45) and the energy MPC with the altitude-aware price.
Run `python -m experiments.shear.study` first (it caches the flights).
"""
import argparse
from multiprocessing import Pool
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from experiments.shear.fields import NAMES, case, field  # noqa: E402
from experiments.shear.study import ROOT, Spec  # noqa: E402

OUT = ROOT / "results" / "shear" / "visuals"
# display name -> (group, controller in the study); colors match experiments/shear/figures.py
PLANES = {"ZW baseline": ("perfect", "ZW"), "WO baseline": ("perfect", "WO"),
          "Energy MPC": ("perfect", "E045"), "Energy + alt. price": ("altprice", "Ealt")}
COLORS = {"ZW baseline": "#2a78d6", "WO baseline": "#1baf7a", "Energy MPC": "#eb6834",
          "Energy + alt. price": "#eda100"}
OPT_LABEL = "trip optimum (least energy possible)"


def load(fld):
    from flightlab.simulator import Log
    logs = {n: Log.load(Spec(g, fld, c).path) for n, (g, c) in PLANES.items()}
    opt = np.load(Spec("perfect", fld, "optimum").path)["s"]
    return logs, opt


def fig_wind(fld, out):
    from analysis.plots import INK, MUTED, _style
    f = field(fld)
    zs = np.linspace(0, 250, 126)
    xs = np.linspace(0, 1500, 151)
    WX, _ = f.grid(xs, zs)
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(12, 4), gridspec_kw={"width_ratios": [1, 2.6]})
    for a in (a1, a2):
        _style(a)
    a1.plot(WX[:, 0], zs, color=INK, lw=2)
    a1.axhline(100, color=MUTED, ls=":", lw=1)
    a1.annotate("cruise / goal altitude", (WX[:, 0].min(), 100), xytext=(2, 4), textcoords="offset points",
                color=MUTED, fontsize=9)
    a1.axvline(0, color=MUTED, lw=1)
    a1.set_xlabel("Horizontal wind w_x [m/s]  (+ tailwind, - headwind)")
    a1.set_ylabel("Altitude z [m]")
    a1.set_title("Wind profile (same everywhere along the route)", loc="left", fontsize=10, color=INK)
    lim = np.abs(WX).max()
    pc = a2.pcolormesh(xs, zs, WX, cmap="RdBu", vmin=-lim, vmax=lim, alpha=0.6, shading="auto")
    cb = fig.colorbar(pc, ax=a2, pad=0.01)
    cb.set_label("w_x [m/s] (+ tailwind)", color=MUTED, fontsize=9)
    X, Z = np.meshgrid(xs, zs)
    sk = (slice(10, None, 20), slice(5, None, 25))
    a2.quiver(X[sk], Z[sk], WX[sk], 0 * WX[sk], color=INK, alpha=0.6, width=0.002)
    a2.plot([0], [100], "o", color=INK)
    a2.plot([1500], [100], "*", color=INK, ms=14)
    a2.annotate("start", (0, 100), xytext=(6, -14), textcoords="offset points", fontsize=9, color=INK)
    a2.annotate("goal", (1500, 100), xytext=(-30, 8), textcoords="offset points", fontsize=9, color=INK)
    a2.set_xlabel("Distance x [m]")
    a2.set_ylabel("Altitude z [m]")
    a2.set_title(case(fld).description, loc="left", fontsize=10, color=INK)
    fig.tight_layout()
    fig.savefig(out, dpi=120)
    plt.close(fig)


def fig_flight(fld, logs, opt, out):
    from analysis import plots
    from analysis.plots import MUTED, plot_run
    plots.COLORS.update(COLORS)
    fig = plot_run(logs, case(fld))
    for ax, k in ((fig.axes[0], 1), (fig.axes[1], 2)):
        ax.plot(opt[:, 0], opt[:, k], color=MUTED, lw=1.6, ls=(0, (5, 3)), label=OPT_LABEL)
    fig.axes[0].set_ylim(min(0, opt[:, 1].min() - 10), None)
    fig.legends[0].remove()
    h, lab = fig.axes[0].get_legend_handles_labels()
    fig.legend(h, lab, loc="upper right", ncol=len(lab), frameon=False, fontsize=9)
    fig.savefig(out, dpi=110)
    plt.close(fig)


def one(args):
    fld, ext = args
    from analysis import plots
    from analysis.animate import animate
    plots.COLORS.update(COLORS)
    OUT.mkdir(parents=True, exist_ok=True)
    logs, opt = load(fld)
    fig_wind(fld, OUT / f"{fld}_wind.png")
    fig_flight(fld, logs, opt, OUT / f"{fld}_flight.png")
    animate(logs, case(fld), OUT / f"{fld}.{ext}", speed=8.0, fps=15, dpi=90, refs={OPT_LABEL: opt})
    return fld


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("fields", nargs="*", default=NAMES)
    ap.add_argument("--gif", action="store_true", help="GIF instead of MP4 (no ffmpeg needed)")
    a = ap.parse_args(argv)
    ext = "gif" if a.gif else "mp4"
    with Pool(min(len(a.fields), 6)) as pool:
        for fld in pool.imap_unordered(one, [(f, ext) for f in a.fields]):
            print("done", fld, flush=True)
    print("in", OUT)


if __name__ == "__main__":
    main()
