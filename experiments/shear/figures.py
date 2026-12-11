"""
Figures and tables of the wind-shear study, from results/shear/runs and reports/archive/wind_shear/summary.csv.

    python -m experiments.shear.figures

Writes reports/archive/wind_shear/figures/*.png and reports/archive/wind_shear/tables.md.
"""
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from experiments.shear.fields import NAMES, field  # noqa: E402
from experiments.shear.study import OUT, Spec  # noqa: E402

FIG = OUT / "figures"
INK, MUTED, GRID = "#0b0b0b", "#52514e", "#e4e3df"
COL = {"ZW": "#2a78d6", "E045": "#eb6834", "WO": "#1baf7a", "FO": "#6250d6",
       "Eflight": "#e87ba4", "Eoracle": "#008300", "Ealt": "#eda100", "EaltF": "#e34948",
       "optimum": "#52514e"}
STYLE = {"optimum": dict(ls="--", lw=1.6), "Eflight": dict(ls=":", lw=2.0), "FO": dict(ls="-.", lw=1.6),
         "Ealt": dict(lw=2.6)}
LABEL = {"ZW": "ZW (still-air speed)", "WO": "WO (measured-wind speed)", "FO": "FO (forecast-wind speed)",
         "E045": "Energy MPC, eta_ref 0.45", "Eflight": "Energy MPC, eta_ref per flight",
         "Eoracle": "Energy MPC, eta_ref of the optimum", "optimum": "Trip optimum (least possible)",
         "Ealt": "Energy MPC + altitude-aware price (new)", "EaltF": "Altitude-aware price, eta_ref per flight"}
CTRL = ("ZW", "WO", "FO", "E045", "Eflight", "Eoracle", "Ealt", "EaltF")
ALT = ("Ealt", "EaltF")              # flown in the "altprice" group


def _style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(MUTED)
    ax.tick_params(colors=MUTED, labelsize=9)
    ax.grid(True, color=GRID, lw=0.8)
    ax.set_axisbelow(True)


def rows():
    with open(OUT / "summary.csv", newline="") as f:
        return list(csv.DictReader(f))


def fnum(r, k):
    try:
        return float(r[k])
    except (KeyError, TypeError, ValueError):
        return np.nan


def fair(rs, group, fld, ctrl, seed=-1, scale=0.0, belief="true"):
    if ctrl in ALT:
        group = "altprice"
    for r in rs:
        if (r["group"] == group and r["field"] == fld and r["controller"] == ctrl
                and int(r["seed"]) == seed and float(r["scale"]) == scale and r["belief"] == belief):
            return fnum(r, "fair energy [J]"), r
    return np.nan, None


def path_of(spec):
    if spec.controller == "optimum":
        d = np.load(spec.path)
        return d["s"]
    from flightlab.simulator import Log
    return Log.load(spec.path).s


def fig_paths(rs):
    """Altitude and airspeed along the route, tail4 and head4."""
    fig, axs = plt.subplots(2, 2, figsize=(12, 7.2), sharex=True)
    for j, fld in enumerate(("tail4", "head4")):
        for c in ("ZW", "WO", "E045", "Eflight", "Ealt", "optimum"):
            s = path_of(Spec("altprice" if c in ALT else "perfect", fld, c))
            kw = {"color": COL[c], "lw": 1.8, "label": LABEL[c], **STYLE.get(c, {})}
            axs[0, j].plot(s[:, 0], s[:, 1], **kw)
            axs[1, j].plot(s[:, 0], s[:, 2], **kw)
        xs = np.linspace(0, 1500, 50)
        cone = 10 + 0.1 * (1500 - xs)
        for sgn in (1, -1):
            axs[0, j].plot(xs, 100 + sgn * cone, color=MUTED, lw=0.8, ls=(0, (1, 2)))
        kind = "Tailwind" if fld.startswith("tail") else "Headwind"
        axs[0, j].set_title(f"{kind} growing with altitude (4 m/s at 100 m, 8 m/s at 200 m)",
                            loc="left", fontsize=11, color=INK)
        axs[0, j].set_ylabel("Altitude z [m]", fontsize=9)
        axs[1, j].set_ylabel("Airspeed V [m/s]", fontsize=9)
        axs[1, j].set_xlabel("Distance x [m]", fontsize=9)
        axs[0, j].set_ylim(0, 280)
        for ax in axs[:, j]:
            _style(ax)
        # wind scale on the right of the altitude panel
        ax2 = axs[0, j].twinx()
        ax2.set_ylim(np.array(axs[0, j].get_ylim()) * abs(float(np.ravel(field(fld)(0, 1)[0])[0])))
        ax2.set_ylabel("|wind| at that altitude [m/s]", fontsize=9, color=MUTED)
        ax2.tick_params(colors=MUTED, labelsize=8)
        for s in ("top", "left", "bottom"):
            ax2.spines[s].set_visible(False)
    h, lab = axs[0, 0].get_legend_handles_labels()
    fig.legend(h, lab, loc="lower center", ncol=3, frameon=False, fontsize=9)
    fig.text(0.01, 0.985, "Dotted: goal cone. Every flight starts at 100 m and ends 20 m short of the goal at 100 m.",
             fontsize=9, color=MUTED, va="top")
    fig.tight_layout(rect=(0, 0.08, 1, 0.97))
    fig.savefig(FIG / "paths.png", dpi=130)
    plt.close(fig)


def fig_savings(rs):
    """Fair energy saved against WO, every field, perfect forecast."""
    fig, ax = plt.subplots(figsize=(11, 4.6))
    xs = np.arange(len(NAMES))
    series = ("ZW", "FO", "E045", "Eflight", "Eoracle", "Ealt", "EaltF", "optimum")
    w = 0.1
    for i, c in enumerate(series):
        vals = []
        for f in NAMES:
            base, _ = fair(rs, "perfect", f, "WO")
            e, _ = fair(rs, "perfect", f, c)
            vals.append(100 * (base - e) / base)
        ax.bar(xs + (i - (len(series) - 1) / 2) * w, vals, w * 0.9, color=COL[c], label=LABEL[c])
    ax.axhline(0, color=MUTED, lw=1)
    ax.set_xticks(xs, [f"{'tail' if n.startswith('tail') else 'head'}wind {n[4:]} m/s" for n in NAMES])
    ax.set_ylabel("Fair energy saved vs WO [%]", fontsize=9)
    ax.set_title("Perfect forecast: fair energy saved against the measured-wind baseline (higher is better)",
                 loc="left", fontsize=11, color=INK)
    _style(ax)
    ax.legend(frameon=False, fontsize=8, ncol=3, loc="lower left")
    fig.tight_layout()
    fig.savefig(FIG / "savings.png", dpi=130)
    plt.close(fig)


def fig_eta(rs):
    fig, axs = plt.subplots(1, 2, figsize=(11, 4))
    from experiments.shear.study import ETAS, optimum_eta
    for ax, fld in zip(axs, ("tail4", "head4")):
        base, _ = fair(rs, "perfect", fld, "WO")
        pts = [(e, fair(rs, "eta", fld, f"E{e:.2f}")[0]) for e in ETAS] + [(0.45, fair(rs, "perfect", fld, "E045")[0])]
        pts.sort()
        e, v = np.array(pts).T
        ax.plot(e, 100 * (base - v) / base, color=COL["E045"], marker="o", lw=2, label="Energy MPC, fixed eta_ref")
        eo = optimum_eta(fld)
        vo = fair(rs, "perfect", fld, "Eoracle")[0]
        ax.plot([eo], [100 * (base - vo) / base], marker="*", ms=14, color=COL["Eoracle"], ls="",
                label=f"eta_ref of the optimum ({eo:.3f})")
        r = fair(rs, "perfect", fld, "Eflight")
        ax.plot([fnum(r[1], "eta_ref mean")], [100 * (base - r[0]) / base], marker="D", ms=8, ls="",
                color=COL["Eflight"], label=f"eta_ref per flight ({fnum(r[1], 'eta_ref mean'):.3f})")
        va = fair(rs, "perfect", fld, "Ealt")[0]
        ax.plot([0.45], [100 * (base - va) / base], marker="s", ms=9, ls="", color=COL["Ealt"],
                label="Altitude-aware price, eta_ref 0.45")
        vopt = fair(rs, "perfect", fld, "optimum")[0]
        ax.axhline(100 * (base - vopt) / base, color=COL["optimum"], ls="--", lw=1.2, label="Trip optimum")
        ax.axhline(0, color=MUTED, lw=1)
        kind = "Tailwind" if fld.startswith("tail") else "Headwind"
        ax.set_title(f"{kind} shear, 4 m/s at 100 m", loc="left", fontsize=11, color=INK)
        ax.set_xlabel("eta_ref in the controller", fontsize=9)
        ax.set_ylabel("Fair energy saved vs WO [%]", fontsize=9)
        _style(ax)
        ax.legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(FIG / "eta_ref.png", dpi=130)
    plt.close(fig)


def fig_errors(rs):
    fig, axs = plt.subplots(1, 2, figsize=(11, 4))
    from experiments.shear.study import SEEDS
    for ax, fld in zip(axs, ("tail4", "head4")):
        for k, c in enumerate(("ZW", "E045", "Eflight", "Eoracle", "Ealt", "EaltF")):
            for sc in (1.0, 2.0):
                vals, clean = [], []
                for s in SEEDS:
                    base = fair(rs, "errors", fld, "WO", s, sc)[0]
                    v, r = fair(rs, "errors", fld, c, s, sc)
                    vals.append(100 * (base - v) / base)
                    clean.append(r is not None and r["clean"] == "True")
                x = sc + (k - 2.5) * 0.1
                ax.scatter([x] * len(vals), vals, s=22, color=COL[c],
                           marker="o", facecolors=[COL[c] if cl else "none" for cl in clean],
                           label=LABEL[c] if sc == 1.0 else None)
        ax.axhline(0, color=MUTED, lw=1)
        ax.set_xticks([1, 2], ["1x default error", "2x default error"])
        kind = "Tailwind" if fld.startswith("tail") else "Headwind"
        ax.set_title(f"{kind} shear, forecast errors (5 seeds; hollow = not clean)", loc="left",
                     fontsize=10, color=INK)
        ax.set_ylabel("Fair energy saved vs WO [%]", fontsize=9)
        _style(ax)
    axs[0].legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(FIG / "errors.png", dpi=130)
    plt.close(fig)


def tables(rs):
    """Markdown tables for the doc."""
    out = []
    out.append("## Perfect forecast: fair energy [J] and saving vs WO\n")
    out.append("| Field | " + " | ".join(("optimum",) + CTRL) + " |")
    out.append("|---|" + "---|" * (len(CTRL) + 1))
    for f in NAMES:
        base = fair(rs, "perfect", f, "WO")[0]
        cells = []
        for c in ("optimum",) + CTRL:
            v, r = fair(rs, "perfect", f, c)
            flag = "" if (r is None or r["clean"] == "True") else " (not clean)"
            cells.append(f"{v:.0f} ({100 * (base - v) / base:+.1f}%){flag}")
        out.append(f"| {f} | " + " | ".join(cells) + " |")
    out.append("\n## Perfect forecast: mean altitude [m], highest/lowest [m], mean airspeed and ground speed [m/s]\n")
    out.append("| Field | Controller | z mean | z max | z min | V mean | ground speed | eta_ref |")
    out.append("|---|---|---|---|---|---|---|---|")
    for f in NAMES:
        for c in ("optimum",) + CTRL:
            _, r = fair(rs, "perfect", f, c)
            if r is None:
                continue
            out.append(f"| {f} | {c} | {fnum(r, 'z mean [m]'):.0f} | {fnum(r, 'z max [m]'):.0f} | "
                       f"{fnum(r, 'z min [m]'):.0f} | {fnum(r, 'V mean [m/s]'):.2f} | "
                       f"{fnum(r, 'ground speed mean [m/s]'):.2f} | {fnum(r, 'eta_ref mean'):.3f} |")
    out.append("\n## eta_ref sweep (perfect forecast): fair energy [J], saving vs WO, highest/lowest altitude\n")
    out.append("| Field | eta_ref | fair energy | vs WO | z max | z min | clean |")
    out.append("|---|---|---|---|---|---|---|")
    from experiments.shear.study import ETAS
    for f in ("tail4", "head4"):
        base = fair(rs, "perfect", f, "WO")[0]
        items = [(e, fair(rs, "eta", f, f"E{e:.2f}")) for e in ETAS] + [(0.45, fair(rs, "perfect", f, "E045"))]
        for e, (v, r) in sorted(items, key=lambda t: t[0]):
            if r is None:
                continue
            out.append(f"| {f} | {e:.2f} | {v:.0f} | {100 * (base - v) / base:+.1f}% | "
                       f"{fnum(r, 'z max [m]'):.0f} | {fnum(r, 'z min [m]'):.0f} | {r['clean']} |")
    out.append("\n## Forecast errors: mean saving vs WO over 5 seeds (min to max), clean flights\n")
    out.append("| Field | error | ZW | E045 | Eflight | Eoracle | Ealt | EaltF | clean ZW/WO/E045/Eflight/Eoracle/Ealt/EaltF |")
    out.append("|---|---|---|---|---|---|---|---|---|")
    from experiments.shear.study import SEEDS
    for f in ("tail4", "head4"):
        for sc in (1.0, 2.0):
            cells, cl = [], []
            for c in ("ZW", "WO", "E045", "Eflight", "Eoracle", "Ealt", "EaltF"):
                vals, n = [], 0
                for s in SEEDS:
                    base = fair(rs, "errors", f, "WO", s, sc)[0]
                    v, r = fair(rs, "errors", f, c, s, sc)
                    vals.append(100 * (base - v) / base)
                    n += int(r is not None and r["clean"] == "True")
                cl.append(str(n))
                if c != "WO":
                    vals = np.array(vals)
                    cells.append(f"{np.nanmean(vals):+.1f}% ({np.nanmin(vals):+.1f} to {np.nanmax(vals):+.1f})")
            out.append(f"| {f} | {sc:g}x | " + " | ".join(cells) + f" | {'/'.join(cl)} of 5 |")
    out.append("\n## Wrong forecast of the shear: saving vs WO (perfect-forecast WO), altitude range\n")
    out.append("| Field | forecast | FO | E045 | Eflight | Ealt | EaltF |")
    out.append("|---|---|---|---|---|---|---|")
    for f in ("tail4", "head4"):
        base = fair(rs, "perfect", f, "WO")[0]
        for b in ("true", "uniform", "half", "x1.5"):
            cells = []
            for c in ("FO", "E045", "Eflight", "Ealt", "EaltF"):
                g = "perfect" if b == "true" else "belief"
                v, r = fair(rs, g, f, c, belief=b)
                if r is None:
                    cells.append("-")
                    continue
                flag = "" if r["clean"] == "True" else ", not clean"
                cells.append(f"{100 * (base - v) / base:+.1f}% (z {fnum(r, 'z min [m]'):.0f}-{fnum(r, 'z max [m]'):.0f}{flag})")
            out.append(f"| {f} | {b} | " + " | ".join(cells) + " |")
    (OUT / "tables.md").write_text("\n".join(out) + "\n", encoding="utf-8")


def main():
    FIG.mkdir(parents=True, exist_ok=True)
    rs = rows()
    groups = {r["group"] for r in rs}
    if "perfect" in groups:
        fig_paths(rs)
        fig_savings(rs)
    if "eta" in groups:
        fig_eta(rs)
    if "errors" in groups:
        fig_errors(rs)
    tables(rs)
    print("figures in", FIG, "and", OUT / "tables.md")


if __name__ == "__main__":
    main()
