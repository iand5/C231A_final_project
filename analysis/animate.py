"""
Animate one or more flights of the same case as a GIF or MP4: a side view with the forecast vertical
wind in the background, each plane's trail and current MPC plan, and the fair energy used so far.

    python -m analysis.animate results/runs/rising_air/Baseline_wind_optimized__perfect.npz results/runs/rising_air/energy__perfect.npz
    python -m analysis.animate <logs...> --out results/figures/rising_air.mp4 --speed 6 --fps 20

MP4 needs ffmpeg on the PATH; GIF works everywhere. Or from Python:
    from analysis.animate import animate
    animate({"Baseline_wind_optimized": log_b, "energy": log_e}, case, "results/figures/rising_air.gif")
"""
import argparse
from pathlib import Path

import matplotlib
import numpy as np

from flightlab.model import params as P

from .plots import INK, MUTED, _style, color, fair_energy_curve


def animate(logs, case=None, out="results/figures/flight.gif", speed=8.0, fps=15, dpi=90, refs=None):
    """speed: simulated seconds per real second. refs: {label: states (n x 4)} drawn as fixed gray
    dashed paths (e.g. the trip optimum). Returns the output path."""
    import matplotlib.pyplot as plt
    from matplotlib import animation
    from matplotlib.markers import MarkerStyle

    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    names = list(logs)
    first = logs[names[0]]
    goal = first.goal
    t_max = max(float(l.t[-1]) for l in logs.values())
    frames = np.arange(0.0, t_max + 1e-9, speed / fps)
    frames = np.append(frames, [t_max] * int(fps))            # hold the last frame for 1 s

    refs = refs or {}
    zs_all = np.concatenate([l.s[:, 1] for l in logs.values()] + [np.asarray(r)[:, 1] for r in refs.values()]
                            + [[goal[1]]])
    z_lo, z_hi = zs_all.min() - 25, zs_all.max() + 25
    x_lo, x_hi = -20, goal[0] + 60

    fig = plt.figure(figsize=(12, 6.4))
    gs = fig.add_gridspec(2, 1, height_ratios=[2.2, 1])
    ax, ax_e = fig.add_subplot(gs[0]), fig.add_subplot(gs[1])
    for a in (ax, ax_e):
        _style(a)

    # forecast vertical wind as a faint background (green = rising, brown = sinking); if there is no
    # vertical wind but the horizontal wind changes (e.g. wind shear), the horizontal wind instead
    # (blue = tailwind, red = headwind)
    if case is not None:
        xs, zs = np.linspace(x_lo, x_hi, 220), np.linspace(z_lo, z_hi, 80)
        WX, WZ = case.forecast.grid(xs, zs)
        if np.abs(WZ).max() < 0.05 and np.ptp(WX) > 0.1:
            lim = np.abs(WX).max()
            pc = ax.pcolormesh(xs, zs, WX, cmap="RdBu", vmin=-lim, vmax=lim, alpha=0.35, shading="auto",
                               rasterized=True)
            label = "forecast horizontal wind [m/s] (+ tailwind)"
        else:
            lim = max(0.5, np.abs(WZ).max())
            pc = ax.pcolormesh(xs, zs, WZ, cmap="BrBG", vmin=-lim, vmax=lim, alpha=0.35, shading="auto",
                               rasterized=True)
            label = "forecast vertical wind [m/s]"
        cb = fig.colorbar(pc, ax=ax, pad=0.01, fraction=0.03)
        cb.set_label(label, color=MUTED, fontsize=9)
        cb.ax.tick_params(labelsize=8, colors=MUTED)
        if np.abs(WX).max() > 0.1:
            sx, sz = slice(None, None, 22), slice(None, None, 16)
            ax.quiver(xs[sx], zs[sz], WX[sz, sx], WZ[sz, sx], color=MUTED, alpha=0.5, width=0.0015)
    for label, r in refs.items():
        r = np.asarray(r)
        ax.plot(r[:, 0], r[:, 1], color=MUTED, lw=1.6, ls=(0, (5, 3)), label=label)
    xc = np.linspace(0, goal[0], 100)
    cone = P.R_G / 2 + P.CONE_SLOPE * (goal[0] - xc)
    ax.plot(xc, goal[1] + cone, ls=":", color=MUTED, lw=1)
    ax.plot(xc, goal[1] - cone, ls=":", color=MUTED, lw=1)
    ax.add_patch(matplotlib.patches.Ellipse(goal, 2 * P.R_G, 2 * P.R_G, fill=False, ec=INK, lw=1.2))
    ax.set_xlim(x_lo, x_hi)
    ax.set_ylim(z_lo, z_hi)
    ax.set_xlabel("Distance x [m]")
    ax.set_ylabel("Altitude z [m]")
    title = case.description if case is not None else ""
    if first.meta.get("error_scale"):
        title += f"  (forecast errors x{first.meta['error_scale']:g}, seed {first.meta['seed']})"
    ax.set_title(title + "   vertical scale exaggerated; dashed = current MPC plan",
                 fontsize=10, color=INK, loc="left")

    ax_e.set_xlim(0, t_max * 1.02)
    fair = {n: fair_energy_curve(l) / 1e3 for n, l in logs.items()}
    ax_e.set_ylim(min(0, min(f.min() for f in fair.values())) * 1.05, max(f.max() for f in fair.values()) * 1.12)
    ax_e.set_xlabel("Time [s]")
    ax_e.set_ylabel("Fair energy used [kJ]")

    art = {}
    for i, n in enumerate(names):
        c = color(n, i)
        art[n] = dict(
            trail=ax.plot([], [], color=c, lw=2, label=n)[0],
            plan=ax.plot([], [], color=c, lw=1.2, ls="--")[0],
            plane=ax.plot([], [], ls="", color=c, ms=13, mec="white", mew=1.0)[0],
            energy=ax_e.plot([], [], color=c, lw=2, label=n)[0],
            label=ax_e.annotate("", (0, 0), xytext=(0, 0), textcoords="data", color=INK,
                                fontsize=9, va="center"),
        )
    ax.legend(loc="upper left", frameon=False, fontsize=9)
    info = ax.text(0.99, 0.97, "", transform=ax.transAxes, ha="right", va="top", fontsize=9, color=INK,
                   family="monospace", bbox=dict(fc="white", ec="none", alpha=0.75))
    fig.tight_layout()

    def draw(t):
        lines = [f"t = {t:5.1f} s"]
        for n in names:
            log, a = logs[n], art[n]
            k = int(np.searchsorted(log.t, t, side="right")) - 1
            k = max(0, min(k, len(log.t) - 1))
            x, z, V, g = log.s[k]
            a["trail"].set_data(log.s[:k + 1, 0], log.s[:k + 1, 1])
            a["plane"].set_data([x], [z])
            a["plane"].set_marker(MarkerStyle((3, 0, np.rad2deg(g) - 90)))
            a["energy"].set_data(log.t[:k + 1], fair[n][:k + 1])
            a["label"].xy = (log.t[k], fair[n][k])
            a["label"].set_text(f"{fair[n][k]:.1f} kJ")
            c = log.ctrl
            if c and "plan_S" in c:
                j = int(np.searchsorted(c["t"], log.t[k], side="right")) - 1
                if j >= 0 and k < len(log.t) - 1:
                    a["plan"].set_data(c["plan_S"][j][:, 0], c["plan_S"][j][:, 1])
                else:
                    a["plan"].set_data([], [])
            done = "  (at goal)" if (k == len(log.t) - 1 and log.reached) else ""
            ua = log.u_act[k]
            lines.append(f"{n:>9}: V {V:5.2f} m/s  throttle {ua[0]:4.2f}{done}")
        info.set_text("\n".join(lines))
        lo, hi = ax_e.get_ylim()                     # nudge the energy labels apart
        prev = None
        for n in sorted(names, key=lambda m: art[m]["label"].xy[1]):
            lab = art[n]["label"]
            te, e = lab.xy
            y = e if prev is None else max(e, prev + 0.07 * (hi - lo))
            lab.xyann = (te + 0.01 * t_max, y)
            prev = y
        return []

    anim = animation.FuncAnimation(fig, draw, frames=frames, blit=False)
    if out.suffix.lower() == ".mp4":
        writer = animation.FFMpegWriter(fps=fps, bitrate=2400)
    else:
        writer = animation.PillowWriter(fps=fps)
    anim.save(out, writer=writer, dpi=dpi)
    plt.close(fig)
    return out


def main(argv=None):
    matplotlib.use("Agg")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logs", nargs="+", help="saved .npz runs of the same case")
    ap.add_argument("--out", default=None, help=".gif or .mp4 (default: results/figures/<case>__<errors>.gif)")
    ap.add_argument("--speed", type=float, default=8.0, help="simulated seconds per real second")
    ap.add_argument("--fps", type=int, default=15)
    a = ap.parse_args(argv)
    from flightlab.simulator import Log
    from flightlab.wind import cases
    logs = {}
    for p in a.logs:
        log = Log.load(p)
        logs[log.meta.get("controller", Path(p).stem)] = log
    meta = next(iter(logs.values())).meta
    case = cases.get(meta["case"], **meta.get("case_kwargs", {})) if "case" in meta else None
    p0 = Path(a.logs[0])
    out = a.out or Path("results/figures") / f"{p0.parent.name}__{p0.stem.split('__')[-1]}.gif"
    print("saved", animate(logs, case, out, a.speed, a.fps))


if __name__ == "__main__":
    main()
