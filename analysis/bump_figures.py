"""
Figures and the committed summary table for the rising- and sinking-air study
(docs/rising_sinking_air.md). Reads the flights cached by experiments.bump_study.

    python -m experiments.bump_study          # the flights (results/bump/, not in git)
    python -m analysis.bump_figures           # figures and summary.csv in reports/rising_sinking_air/
"""
import csv
import shutil
from collections import defaultdict
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from analysis.plots import COLORS, INK, MUTED, _style, fair_energy_curve  # noqa: E402
from experiments.bump_study import ALL, MATCHED_ETA, OUT, Spec, marginal_efficiency  # noqa: E402
from flightlab.model import params as P  # noqa: E402
from flightlab.model.dynamics import mech_energy  # noqa: E402
from flightlab.simulator import Log  # noqa: E402

REPORT = Path("reports/rising_sinking_air")
FIG = REPORT / "figures"
SHORT = {"Baseline_zero_wind_optimized": "Baseline, still-air speed",
         "Baseline_wind_optimized": "Baseline, measured-wind speed",
         "energy": "Energy MPC", "optimum": "Trip optimum"}
CASES = ("rising", "sinking")
TITLE = {"rising": "Rising air, 3 m/s", "sinking": "Sinking air, 3 m/s"}
SEQ = ["#b9d2f5", "#7fb0ea", "#2a78d6", "#1b4f91", "#0d2c54", "#000000"]   # light to dark, one hue


def rows():
    with open(OUT / "summary.csv", newline="") as fh:
        out = list(csv.DictReader(fh))
    for r in out:
        for k, v in r.items():
            try:
                r[k] = float(v)
            except (TypeError, ValueError):
                pass
        r["clean"] = r["clean"] == "True"
    return list({r["key"]: r for r in out}.values())      # a flight listed in two groups counts once


def pick(rs, **kw):
    """Rows matching every key = value given."""
    return [r for r in rs if all(r.get(k) == v for k, v in kw.items())]


def one(rs, **kw):
    m = pick(rs, **kw)
    if len(m) != 1:
        raise LookupError(f"{len(m)} rows for {kw}")
    return m[0]


def load(key):
    return Log.load(OUT / "runs" / f"{key}.npz")


def load_opt(key):
    o = np.load(OUT / "runs" / f"{key}.npz")
    s, t, Pb = o["s"], o["t"], o["P_b"]
    E_b = np.concatenate([[0.0], np.cumsum(Pb * float(o["h"]))])
    E = mech_energy(s[:, 1], s[:, 2])
    return {"x": s[:, 0], "z": s[:, 1], "V": s[:, 2], "u": o["u"], "t": t,
            "fair": E_b - (E - E[0]) / P.ETA_REF}


def base(case, controller, **kw):
    return Spec("headline", case, controller, **kw).key


def save(fig, name):
    FIG.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIG / name, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print("figure:", FIG / name)


def cone(ax, goal):
    xs = np.linspace(0, goal[0], 50)
    half = P.R_G / 2 + P.CONE_SLOPE * (goal[0] - xs)
    for sgn in (1, -1):
        ax.plot(xs, goal[1] + sgn * half, color=MUTED, lw=0.8, ls=":")


# ------------------------------------------------------------------ figures
def fig_headline(rs):
    """The three controllers and the trip optimum through each column."""
    for case in CASES:
        fig, axs = plt.subplots(2, 2, figsize=(11, 6.4), sharex=True)
        o = load_opt(base(case, "optimum"))
        for c in ALL:
            log = load(base(case, c))
            x = log.s[:, 0]
            axs[0, 0].plot(x, log.s[:, 1], color=COLORS[c], lw=1.8, label=SHORT[c])
            axs[0, 1].plot(x, log.s[:, 2], color=COLORS[c], lw=1.8)
            axs[1, 0].plot(x[1:], log.u_act[1:, 0], color=COLORS[c], lw=1.8)
            axs[1, 1].plot(x, fair_energy_curve(log) / 1e3, color=COLORS[c], lw=1.8)
        axs[0, 0].plot(o["x"], o["z"], color=INK, lw=1.4, ls="--", label=SHORT["optimum"])
        axs[0, 1].plot(o["x"], o["V"], color=INK, lw=1.4, ls="--")
        axs[1, 0].plot(o["x"][:-1], o["u"][:, 0], color=INK, lw=1.4, ls="--")
        axs[1, 1].plot(o["x"], o["fair"] / 1e3, color=INK, lw=1.4, ls="--")
        cone(axs[0, 0], (1500.0, 100.0))
        axs[0, 1].axhline(P.V_MIN, color=MUTED, lw=0.8, ls=":")
        for ax, t in zip(axs.ravel(), ["Altitude [m]", "Airspeed [m/s]", "Throttle [-]",
                                       "Fair energy used so far [kJ]"]):
            ax.set_title(t, loc="left", fontsize=10)
            ax.axvspan(650, 850, color="#f1f0ec", zorder=0)
            _style(ax)
        axs[0, 0].set_ylim(40, 190)
        for ax in axs[1]:
            ax.set_xlabel("Distance flown x [m]")
        fig.legend(loc="upper center", ncol=4, frameon=False, fontsize=9, bbox_to_anchor=(0.5, 1.0))
        fig.suptitle(f"{TITLE[case]} (shaded: within one width of the centre), perfect forecast",
                     x=0.01, ha="left", y=1.05, fontsize=11)
        save(fig, f"headline_{case}.png")


def fig_horizon(rs):
    """Energy MPC with four horizon lengths: altitude, and fair energy against the references."""
    fig, axs = plt.subplots(2, 2, figsize=(11, 6.4))
    Ns = [10, 20, 40, 60]
    for j, case in enumerate(CASES):
        ax = axs[0, j]
        for i, n in enumerate(Ns):
            ck = () if n == 20 else (("N", n),)
            key = Spec("horizon", case, "energy", ck=ck).key
            log = load(key)
            ax.plot(log.s[:, 0], log.s[:, 1], color=SEQ[i + 1], lw=1.7, label=f"N = {n} ({n // 2} s)")
        o = load_opt(base(case, "optimum"))
        ax.plot(o["x"], o["z"], color="#eb6834", lw=1.4, ls="--", label="Trip optimum")
        cone(ax, (1500.0, 100.0))
        ax.set_ylim(40, 190)
        ax.set_title(f"{TITLE[case]}: altitude [m]", loc="left", fontsize=10)
        ax.set_xlabel("Distance flown x [m]")
        ax.legend(frameon=False, fontsize=8, loc="lower left", ncol=2)
        _style(ax)

        ax = axs[1, j]
        vals = []
        for n in Ns:
            ck = () if n == 20 else (("N", n),)
            vals.append(one(rs, key=Spec("horizon", case, "energy", ck=ck).key)["fair energy [J]"])
        ax.bar([str(n) for n in Ns], vals, color=[SEQ[i + 1] for i in range(4)], width=0.6)
        for i, v in enumerate(vals):
            ax.text(i, v, f"{v:.0f}", ha="center", va="bottom", fontsize=9, color=INK)
        refs = [("Baseline, measured-wind speed", one(rs, key=base(case, "Baseline_wind_optimized"))),
                ("Trip optimum", one(rs, key=base(case, "optimum")))]
        for (name, r), col in zip(refs, ["#1baf7a", "#eb6834"]):
            ax.axhline(r["fair energy [J]"], color=col, lw=1.3, ls="--")
            ax.text(5.55, r["fair energy [J]"], f"{name} ", color=col, fontsize=8, va="bottom", ha="right")
        lo = min(vals + [r["fair energy [J]"] for _, r in refs])
        hi = max(vals + [r["fair energy [J]"] for _, r in refs])
        ax.set_ylim(lo - 0.25 * (hi - lo), hi + 0.2 * (hi - lo))
        ax.set_xlim(-0.6, 5.6)
        ax.set_title(f"{TITLE[case]}: fair energy [J] by horizon N", loc="left", fontsize=10)
        _style(ax)
    fig.tight_layout()
    save(fig, "horizon.png")


def fig_eta(rs):
    """Fair energy of the energy MPC against eta_ref, with the references."""
    fig, axs = plt.subplots(1, 2, figsize=(11, 3.6))
    etas = [0.40, 0.42, 0.44, 0.45, 0.46, 0.48, 0.50, 0.52, 0.55, 0.60]
    for ax, case in zip(axs, CASES):
        vals = []
        for e in etas:
            ck = () if e == 0.45 else (("eta_ref", e),)
            vals.append(one(rs, key=Spec("eta", case, "energy", ck=ck).key)["fair energy [J]"])
        ax.plot(etas, vals, color=COLORS["energy"], lw=1.8, marker="o", label=SHORT["energy"])
        for c in ("Baseline_wind_optimized", "Baseline_zero_wind_optimized", "optimum"):
            v = one(rs, key=base(case, c))["fair energy [J]"]
            ax.axhline(v, color=COLORS.get(c, INK), lw=1.2, ls="--", label=SHORT[c])
        ax.axvline(MATCHED_ETA[(case, "", 0)], color=INK, lw=0.9, ls=":")
        ax.text(MATCHED_ETA[(case, "", 0)], ax.get_ylim()[1], " marginal efficiency\n of the trip optimum",
                fontsize=8, va="top", color=INK)
        ax.set_title(f"{TITLE[case]}: fair energy [J] (scored at 0.45)", loc="left", fontsize=10)
        ax.set_xlabel("eta_ref used by the energy MPC")
        _style(ax)
    axs[0].legend(frameon=False, fontsize=8)
    fig.tight_layout()
    save(fig, "eta_ref.png")


def fig_shape(rs):
    """How far each controller is above the trip optimum, for every column flown."""
    variants = [("1 m/s", dict(strength=1.0)), ("2 m/s", dict(strength=2.0)), ("3 m/s", {}),
                ("width 50 m", dict(width=50.0)), ("width 200 m", dict(width=200.0)),
                ("centre 300 m", dict(x_c=300.0)), ("centre 1200 m", dict(x_c=1200.0))]
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.0))
    series = list(ALL) + ["matched"]
    cols = {**COLORS, "matched": "#6250d6"}
    names = {**SHORT, "matched": "Energy MPC, eta_ref matched to the wind"}
    for ax, case in zip(axs, CASES):
        for i, c in enumerate(series):
            ys = []
            for _, kw in variants:
                opt = one(rs, key=Spec("optimum", case, "optimum", **kw).key)["fair energy [J]"]
                if c == "matched":
                    (name, val), = kw.items() if kw else (("", 0),)
                    sp = Spec("x", case, "energy", ck=(("eta_ref", MATCHED_ETA[(case, name, val)]),), **kw)
                else:
                    sp = Spec("x", case, c, **kw)
                ys.append(one(rs, key=sp.key)["fair energy [J]"] - opt)
            xs = np.arange(len(variants)) + (i - 1.5) * 0.2
            ax.bar(xs, ys, width=0.19, color=cols[c], label=names[c])
        ax.axhline(0, color=MUTED, lw=0.8)
        ax.set_xticks(range(len(variants)))
        ax.set_xticklabels([v[0] for v in variants], rotation=25, ha="right", fontsize=8)
        ax.set_title(f"{case.capitalize()} air: fair energy above the trip optimum [J]", loc="left",
                     fontsize=10)
        _style(ax)
    axs[0].legend(frameon=False, fontsize=8)
    fig.tight_layout()
    save(fig, "shape.png")


def saving(e, b):
    return 100.0 * (b - e) / b


def fig_errors(rs):
    """Sinking air: fair energy saved by the energy MPC against each baseline, per seed. (In rising
    air the baseline's fair energy is small, so a percentage is misleading: see fig_tuned_errors.)"""
    fig, axs = plt.subplots(1, 3, figsize=(11, 3.4), sharey=True)
    for ax, kind in zip(axs, ("scale", "added", "both")):
        for b, off in zip(("Baseline_zero_wind_optimized", "Baseline_wind_optimized"), (-0.07, 0.07)):
            means = []
            for scale in (0.5, 1.0, 2.0):
                pts = []
                for seed in range(1, 6):
                    kw = dict(seed=seed, scale=scale, kind=kind)
                    e = one(rs, key=Spec("errors", "sinking", "energy", **kw).key)
                    r = one(rs, key=Spec("errors", "sinking", b, **kw).key)
                    if e["clean"] and r["clean"]:
                        pts.append(saving(e["fair energy [J]"], r["fair energy [J]"]))
                ax.scatter([scale + off] * len(pts), pts, s=14, color=COLORS[b], alpha=0.55, linewidths=0)
                means.append(np.mean(pts) if pts else np.nan)
            ax.plot(np.array([0.5, 1.0, 2.0]) + off, means, color=COLORS[b], lw=1.6, marker="o", ms=4,
                    label=f"against {SHORT[b].lower()}")
        ax.axhline(0, color=MUTED, lw=0.8)
        ax.set_xticks([0.5, 1.0, 2.0])
        ax.set_title(f"Sinking air, {kind} errors", loc="left", fontsize=10)
        ax.set_xlabel("Error size (times the default)")
        _style(ax)
    axs[0].set_ylabel("Fair energy saved [%]")
    axs[0].legend(frameon=False, fontsize=8)
    fig.tight_layout()
    save(fig, "errors_sinking.png")


def fig_mismatch(rs):
    """Fair energy when the forecast column is in the wrong place."""
    shifts = [-200, -100, -50, 0, 50, 100, 200]
    fig, axs = plt.subplots(1, 2, figsize=(11, 3.8))
    for ax, case in zip(axs, CASES):
        for c in ALL:
            ys = []
            for sh in shifts:
                kw = {} if sh == 0 else dict(belief=f"shift{sh}")
                ys.append(one(rs, key=Spec("mismatch", case, c, **kw).key)["fair energy [J]"])
            ax.plot(shifts, ys, color=COLORS[c], lw=1.8, marker="o", ms=4, label=SHORT[c])
        ax.axhline(one(rs, key=base(case, "optimum"))["fair energy [J]"], color=INK, lw=1.2, ls="--",
                   label=SHORT["optimum"])
        ax.set_title(f"{TITLE[case]}: fair energy [J]", loc="left", fontsize=10)
        ax.set_xlabel("Forecast column centre minus the real one [m]")
        _style(ax)
    axs[0].legend(frameon=False, fontsize=8)
    fig.tight_layout()
    save(fig, "mismatch.png")


def fig_lambda(rs):
    """lambda along the route, and the plan's reach, for the energy MPC."""
    fig, axs = plt.subplots(1, 2, figsize=(11, 3.4))
    for ax, case in zip(axs, CASES):
        log = load(base(case, "energy"))
        t_c = np.asarray(log.ctrl["t"], float)
        x_c = np.interp(t_c, log.t, log.s[:, 0])
        ax.plot(x_c, log.ctrl["lambda"], color=COLORS["energy"], lw=1.8, label="lambda, updated")
        ax.axhline(P.LAMBDA_0, color=MUTED, lw=1.0, ls="--", label="still-air value, 5.11 J/m")
        ax.axvspan(650, 850, color="#f1f0ec", zorder=0)
        ax.set_title(f"{TITLE[case]}: lambda [J/m]", loc="left", fontsize=10)
        ax.set_xlabel("Distance flown x [m]")
        _style(ax)
    axs[0].legend(frameon=False, fontsize=8)
    fig.tight_layout()
    save(fig, "lambda.png")


def fig_marginal(rs):
    """Marginal efficiency of the propulsion along the route: trip optimum against the energy MPC."""
    fig, axs = plt.subplots(1, 2, figsize=(11, 3.6), sharey=True)
    for ax, case in zip(axs, CASES):
        o = load_opt(base(case, "optimum"))
        ax.plot(o["x"][:-1], marginal_efficiency(o["V"][:-1], o["u"][:, 0]), color=INK, lw=1.5, ls="--",
                label=SHORT["optimum"])
        log = load(base(case, "energy"))
        ax.plot(log.s[1:, 0], marginal_efficiency(log.s[1:, 2], log.u_act[1:, 0]), color=COLORS["energy"],
                lw=1.7, label="Energy MPC, eta_ref = 0.45")
        eta = MATCHED_ETA[(case, "", 0)]
        log = load(Spec("matched", case, "energy", ck=(("eta_ref", eta),)).key)
        ax.plot(log.s[1:, 0], marginal_efficiency(log.s[1:, 2], log.u_act[1:, 0]), color="#6250d6", lw=1.7,
                label=f"Energy MPC, eta_ref = {eta:.3f}")
        ax.axhline(P.ETA_REF, color=MUTED, lw=0.8, ls=":")
        ax.axvspan(650, 850, color="#f1f0ec", zorder=0)
        ax.set_title(f"{TITLE[case]}: marginal efficiency of the propulsion [-]", loc="left", fontsize=10)
        ax.set_xlabel("Distance flown x [m]")
        ax.legend(frameon=False, fontsize=8)
        _style(ax)
    fig.tight_layout()
    save(fig, "marginal_efficiency.png")


def fig_matched(rs):
    """Rising air: the energy MPC at 0.45 and at the matched eta_ref, with the references."""
    fig, axs = plt.subplots(1, 3, figsize=(12, 3.5))
    eta = MATCHED_ETA[("rising", "", 0)]
    flights = [("Baseline_wind_optimized", base("rising", "Baseline_wind_optimized"), COLORS["Baseline_wind_optimized"]),
               ("Energy MPC, eta_ref = 0.45", base("rising", "energy"), COLORS["energy"]),
               (f"Energy MPC, eta_ref = {eta:.3f}", Spec("m", "rising", "energy", ck=(("eta_ref", eta),)).key,
                "#6250d6")]
    for name, key, col in flights:
        log = load(key)
        x = log.s[:, 0]
        axs[0].plot(x, log.s[:, 1], color=col, lw=1.7, label=SHORT.get(name, name))
        axs[1].plot(x[1:], log.u_act[1:, 0], color=col, lw=1.7)
        axs[2].plot(x, fair_energy_curve(log) / 1e3, color=col, lw=1.7)
    o = load_opt(base("rising", "optimum"))
    axs[0].plot(o["x"], o["z"], color=INK, lw=1.3, ls="--", label=SHORT["optimum"])
    axs[1].plot(o["x"][:-1], o["u"][:, 0], color=INK, lw=1.3, ls="--")
    axs[2].plot(o["x"], o["fair"] / 1e3, color=INK, lw=1.3, ls="--")
    cone(axs[0], (1500.0, 100.0))
    axs[0].set_ylim(40, 190)
    for ax, t in zip(axs, ["Altitude [m]", "Throttle [-]", "Fair energy used so far [kJ]"]):
        ax.set_title(t, loc="left", fontsize=10)
        ax.set_xlabel("Distance flown x [m]")
        ax.axvspan(650, 850, color="#f1f0ec", zorder=0)
        _style(ax)
    fig.legend(loc="upper center", ncol=4, frameon=False, fontsize=8, bbox_to_anchor=(0.5, 1.08))
    fig.tight_layout()
    save(fig, "matched_rising.png")


def fig_tuned_errors(rs):
    """Rising air with forecast errors: fair energy minus the measured-wind baseline's, per seed."""
    fig, axs = plt.subplots(1, 3, figsize=(11, 3.4), sharey=True)
    for ax, kind in zip(axs, ("scale", "added", "both")):
        for label, ck, col, off in (("Energy MPC, eta_ref = 0.45", (), COLORS["energy"], -0.07),
                                    ("Energy MPC, eta_ref = 0.50", (("eta_ref", 0.50),), "#6250d6", 0.07)):
            med = []
            for scale in (0.5, 1.0, 2.0):
                d = []
                for seed in range(1, 6):
                    kw = dict(seed=seed, scale=scale, kind=kind)
                    e = one(rs, key=Spec("e", "rising", "energy", ck=ck, **kw).key)
                    b = one(rs, key=Spec("e", "rising", "Baseline_wind_optimized", **kw).key)
                    d.append(e["fair energy [J]"] - b["fair energy [J]"])
                ax.scatter([scale + off] * 5, d, s=14, color=col, alpha=0.55, linewidths=0)
                med.append(np.median(d))
            ax.plot(np.array([0.5, 1.0, 2.0]) + off, med, color=col, lw=1.6, marker="o", ms=4, label=label)
        ax.axhline(0, color=MUTED, lw=0.8)
        ax.set_yscale("symlog", linthresh=500)
        ax.set_xticks([0.5, 1.0, 2.0])
        ax.set_title(f"{kind} errors", loc="left", fontsize=10)
        ax.set_xlabel("Error size (times the default)")
        _style(ax)
    axs[0].set_ylabel("Fair energy minus the\nmeasured-wind baseline's [J]")
    axs[0].legend(frameon=False, fontsize=8)
    fig.tight_layout()
    save(fig, "errors_rising_tuned.png")


def main():
    rs = rows()
    REPORT.mkdir(parents=True, exist_ok=True)
    shutil.copy(OUT / "summary.csv", REPORT / "summary.csv")
    if (OUT / "solve_times.csv").exists():             # from: python -m experiments.bump_study --timing
        shutil.copy(OUT / "solve_times.csv", REPORT / "solve_times.csv")
    for f in (fig_headline, fig_horizon, fig_eta, fig_shape, fig_errors, fig_mismatch, fig_lambda,
              fig_marginal, fig_matched, fig_tuned_errors):
        f(rs)


if __name__ == "__main__":
    main()
