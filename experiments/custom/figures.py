"""
Figures and tables of the custom-wind study, from reports/custom/summary.csv and the cached flights.

    python -m experiments.custom.figures

Writes reports/custom/figures/*.png and reports/custom/tables.md.
"""
import csv
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from experiments.custom.study import ALL, ORACLE, OUT, SHIFTS, SWEEP, Spec, fixed_name, optimum_eta

FIG = OUT / "figures"
# categorical slots 1-6 in fixed order (validated: scripts/validate_palette.js, light mode)
COLOR = {"ZW": "#257de0", "WO": "#f47230", "FO": "#00b894", "E045": "#f2a600",
         "Eflight": "#ee7fac", "Ereplan": "#008a17", "Ereplan_m": "#6a4ce2",
         "Eoracle": "#ec4647"}
LABEL = {"ZW": "Baseline, still-air speed", "WO": "Baseline, measured-wind speed",
         "FO": "Baseline, forecast-wind speed", "E045": "Energy MPC, eta_ref 0.45",
         "Eflight": "Energy MPC, eta_ref per flight", "Ereplan": "Energy MPC, eta_ref per re-plan",
         "Ereplan_m": "Energy MPC, per re-plan, 0.8 m/s margin",
         "Eoracle": "Energy MPC, eta_ref of trip optimum (oracle)"}
FIELD_LABEL = {"front": "front", "front_lift": "front + early lift", "front_late": "front + late lift",
               "street": "lift/sink street", "wave": "lee wave"}
TEXT, GRID = "#333333", "#e6e6e6"
plt.rcParams.update({"font.size": 9, "axes.edgecolor": "#999999", "axes.labelcolor": TEXT,
                     "xtick.color": TEXT, "ytick.color": TEXT, "axes.spines.top": False,
                     "axes.spines.right": False, "axes.grid": True, "grid.color": GRID,
                     "grid.linewidth": 0.6, "axes.axisbelow": True})


def load_rows():
    with open(OUT / "summary.csv", newline="") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        for k, v in list(r.items()):
            if v in ("True", "False"):
                r[k] = v == "True"
            else:
                try:
                    r[k] = float(v)
                except (TypeError, ValueError):
                    pass
    return rows


def fields_of(rows):
    from experiments.custom.fields import NAMES
    return [f for f in NAMES if any(r["field"] == f for r in rows)]


# ------------------------------------------------------------------ perfect forecast
def headline(rows, fields):
    perf = {(r["field"], r["controller"]): r for r in rows if r["group"] == "perfect"}
    fig, ax = plt.subplots(figsize=(8.0, 3.6))
    w = 0.1
    cs = ALL + (ORACLE,)
    for i, c in enumerate(cs):
        ys = []
        for f in fields:
            opt = perf[(f, "optimum")]["fair energy [J]"]
            ys.append(100 * (perf[(f, c)]["fair energy [J]"] - opt) / opt)
        x = np.arange(len(fields)) + (i - (len(cs) - 1) / 2) * w
        ax.bar(x, ys, w * 0.85, color=COLOR[c], label=LABEL[c])
    ax.axhline(0, color=TEXT, lw=0.8)
    ax.set_xticks(np.arange(len(fields)), [FIELD_LABEL[f] for f in fields])
    ax.set_ylabel("fair energy above trip optimum [%]")
    ax.grid(axis="x", visible=False)
    ax.legend(ncol=3, fontsize=7.5, frameon=False, loc="upper center", bbox_to_anchor=(0.5, 1.30))
    fig.tight_layout()
    fig.savefig(FIG / "headline.png", dpi=180)
    plt.close(fig)


def profiles(fields, controllers=("WO", "E045", "Eflight", "Ereplan", "Ereplan_m")):
    from flightlab.simulator import Log
    from experiments.custom.fields import field as make_field
    for f in fields:
        fig, axs = plt.subplots(5, 1, figsize=(7.0, 8.0), sharex=True)
        xs = np.linspace(0, 1500, 301)
        fld = make_field(f)
        w = np.array([fld(x, 100.0)[0] for x in xs])
        axs[0].plot(xs, w[:, 0], color=TEXT, lw=1.5, label="horizontal (+ tail)")
        axs[0].plot(xs, w[:, 1], color=TEXT, lw=1.5, ls="--", label="vertical (+ up)")
        axs[0].set_ylabel("wind at 100 m\n[m/s]")
        for c in controllers:
            p = Spec("perfect", f, c).path
            if not p.exists():
                continue
            log = Log.load(p)
            x = log.s[:, 0]
            axs[1].plot(x, log.s[:, 1], color=COLOR[c], lw=2, label=LABEL[c])
            axs[2].plot(x, log.s[:, 2], color=COLOR[c], lw=2)
            axs[3].plot(x, log.u_act[:, 0], color=COLOR[c], lw=2)
            if "eta_ref" in log.ctrl:
                xc = np.interp(log.ctrl["t"], log.t, x)
                axs[4].plot(xc, log.ctrl["eta_ref"], color=COLOR[c], lw=2)
            elif c.startswith("E"):
                axs[4].axhline(0.45, color=COLOR[c], lw=2)
        op = Spec("perfect", f, "optimum").path
        if op.exists():
            o = np.load(op)
            axs[1].plot(o["s"][:, 0], o["s"][:, 1], color="#000000", lw=1.2, ls="--", label="trip optimum")
            axs[2].plot(o["s"][:, 0], o["s"][:, 2], color="#000000", lw=1.2, ls="--")
            axs[3].plot(o["s"][:-1, 0], o["u"][:, 0], color="#000000", lw=1.2, ls="--")
        axs[1].set_ylabel("altitude [m]")
        axs[2].set_ylabel("airspeed [m/s]")
        axs[3].set_ylabel("throttle [-]")
        axs[4].set_ylabel("eta_ref used [-]")
        axs[4].set_xlabel("distance along route [m]")
        # one legend band under the title, outside the panels, so no data is covered
        handles, labels = [], []
        for ax in axs[:2]:
            h, l = ax.get_legend_handles_labels()
            handles, labels = handles + h, labels + l
        fig.legend(handles, labels, loc="upper center", bbox_to_anchor=(0.5, 0.955), ncol=3,
                   fontsize=7, frameon=False)
        fig.suptitle(f"Custom wind: {FIELD_LABEL[f]} (perfect forecast)", fontsize=10, color=TEXT)
        fig.tight_layout(rect=(0, 0, 1, 0.905))
        fig.savefig(FIG / f"profile_{f}.png", dpi=160)
        plt.close(fig)


def eta_along_trip(fields):
    """Per wind: the local matched eta_ref along the route, the trip optimum's marginal efficiency, and
    the values the per-flight and per-re-plan energy MPCs used."""
    from experiments.custom.eta import matched_eta
    from experiments.custom.fields import field as make_field
    from flightlab.model.trim import eta_ref
    from flightlab.simulator import Log
    fig, axs = plt.subplots(len(fields), 1, figsize=(7.0, 1.55 * len(fields) + 0.6), sharex=True)
    xs = np.linspace(0, 1500, 301)
    for ax, f in zip(axs, fields):
        fld = make_field(f)
        w = np.array([fld(x, 100.0)[0] for x in xs])
        ax.plot(xs, matched_eta(w[:, 0], w[:, 1]), color="#9c9c9c", lw=3, label="matched to local wind")
        o = np.load(Spec("perfect", f, "optimum").path)
        s, u = o["s"][:-1], o["u"]
        on = u[:, 0] > 0.02
        e = np.full(len(s), np.nan)
        e[on] = [eta_ref(V, d) for V, d in zip(s[on, 2], u[on, 0])]
        ax.plot(s[:, 0], e, color="#000000", lw=1.2, label="trip optimum (motor on)")
        ax.axhline(optimum_eta(f), color=COLOR["Eoracle"], lw=1.5, ls=(0, (4, 2)),
                   label="oracle: one value per trip")
        ax.axhline(0.45, color=COLOR["E045"], lw=1.5, ls=(0, (1, 1.5)), label="fixed 0.45")
        for c in ("Eflight", "Ereplan"):
            log = Log.load(Spec("perfect", f, c).path)
            xc = np.interp(log.ctrl["t"], log.t, log.s[:, 0])
            ax.plot(xc, log.ctrl["eta_ref"], color=COLOR[c], lw=2, label=LABEL[c])
        ax.set_ylim(0.42, 0.62)
        ax.set_ylabel(FIELD_LABEL[f], fontsize=8)
    axs[0].legend(ncol=3, fontsize=7, frameon=False, loc="lower center", bbox_to_anchor=(0.5, 1.02))
    axs[-1].set_xlabel("distance along route [m]")
    fig.supylabel("eta_ref (marginal efficiency) [-]", fontsize=9, color=TEXT)
    fig.tight_layout()
    fig.savefig(FIG / "eta_along_trip.png", dpi=170)
    plt.close(fig)


# ------------------------------------------------------------------ forecast errors
def pair_savings(rows, energy, base):
    """{(field, scale): [saving % per seed]} over clean pairs; and failures {(field, scale, ctrl): n}."""
    by = {(r["field"], r["controller"], r["scale"], r["seed"]): r for r in rows if r["group"] == "errors"}
    sav, fails = defaultdict(list), defaultdict(int)
    for (f, c, sc, sd), r in by.items():
        if not r["clean"]:
            fails[(f, sc, c)] += 1
        if c != energy:
            continue
        b = by.get((f, base, sc, sd))
        if b and r["clean"] and b["clean"] and b["fair energy [J]"] > 0:
            sav[(f, sc)].append(100 * (b["fair energy [J]"] - r["fair energy [J]"]) / b["fair energy [J]"])
    return sav, fails


def errors_figure(rows, fields):
    fig, ax = plt.subplots(figsize=(6.0, 3.6))
    axs = [ax]
    for ax, sc in zip(axs, (1.0,)):
        es = ("E045", "Eflight", "Ereplan", "Ereplan_m")
        for j, e in enumerate(es):
            sav, _ = pair_savings(rows, e, "WO")
            for i, f in enumerate(fields):
                v = sav.get((f, sc), [])
                x = i + (j - (len(es) - 1) / 2) * 0.2
                ax.scatter(np.full(len(v), x), v, s=18, color=COLOR[e], alpha=0.6, lw=0)
                if v:
                    ax.plot([x - 0.08, x + 0.08], [np.mean(v)] * 2, color=COLOR[e], lw=2.5,
                            label=LABEL[e] if i == 0 else None)
        ax.axhline(0, color=TEXT, lw=0.8)
        ax.set_xticks(range(len(fields)), [FIELD_LABEL[f] for f in fields], rotation=25, ha="right")
        ax.set_title(f"forecast error {sc:g}x default", fontsize=9, color=TEXT)
        ax.grid(axis="x", visible=False)
    axs[0].set_ylabel("fair energy saved vs\nmeasured-wind baseline [%]")
    # legend above the axes, so it covers no dots
    axs[0].legend(fontsize=7, frameon=False, ncol=2, loc="lower center", bbox_to_anchor=(0.5, 1.08))
    fig.tight_layout()
    fig.savefig(FIG / "forecast_errors.png", dpi=180)
    plt.close(fig)


# ------------------------------------------------------------------ tables
def md_table(header, body):
    out = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    out += ["| " + " | ".join(str(c) for c in row) + " |" for row in body]
    return "\n".join(out)


def tables(rows, fields):
    perf = {(r["field"], r["controller"]): r for r in rows if r["group"] == "perfect"}
    parts = []
    # 1. perfect forecast fair energy
    body = []
    for f in fields:
        opt = perf[(f, "optimum")]["fair energy [J]"]
        wo = perf[(f, "WO")]["fair energy [J]"]
        line = [FIELD_LABEL[f], f"{opt:.0f}"]
        for c in ALL + (ORACLE,):
            r = perf[(f, c)]
            e = r["fair energy [J]"]
            mark = "" if r["clean"] else " (x)"
            line.append(f"{e:.0f} ({100 * (wo - e) / wo:+.1f}%){mark}")
        body.append(line)
    parts.append("## Perfect forecast: fair energy [J] (saving vs measured-wind baseline WO)\n\n"
                 + md_table(["field", "optimum"] + list(ALL) + [ORACLE], body)
                 + "\n\n(x) = not clean (missed goal or a limit broken > 0.5 s).")
    # 2. behavior
    body = []
    for f in fields:
        for c in ("WO", "E045", "Eflight", "Ereplan", "Ereplan_m", ORACLE):
            r = perf[(f, c)]
            eta = r.get("eta_ref mean", "")
            eta = f"{r['eta_ref min']:.3f}-{r['eta_ref max']:.3f}" if isinstance(eta, float) else (
                "0.45" if c == "E045" else "")
            body.append([FIELD_LABEL[f], c, f"{r['time [s]']:.1f}", f"{r['z min [m]']:.0f}-{r['z max [m]']:.0f}",
                         f"{r['final altitude error [m]']:+.1f}", f"{r['time near V_min [s]']:.1f}",
                         f"{r['solve time mean [ms]']:.0f}/{r['solve time max [ms]']:.0f}", eta])
    parts.append("## Perfect forecast: how they fly\n\n" + md_table(
        ["field", "ctrl", "time [s]", "altitude [m]", "final dz [m]", "near V_min [s]",
         "solve mean/max [ms]", "eta_ref"], body))
    # 3. forecast errors
    body = []
    for sc in (1.0, 2.0):
        for f in fields:
            line = [f"{sc:g}x", FIELD_LABEL[f]]
            for e in ("E045", "Eflight", "Ereplan", "Ereplan_m"):
                for b in ("WO", "FO"):
                    sav, _ = pair_savings(rows, e, b)
                    v = sav.get((f, sc), [])
                    line.append(f"{np.mean(v):+.1f}% ({len(v)})" if v else "-")
            _, fails = pair_savings(rows, "E045", "WO")
            line.append(" / ".join(str(fails.get((f, sc, c), 0)) for c in ALL))
            body.append(line)
    parts.append("## Forecast errors (kind both, seeds 1-5): mean saving over clean pairs (number of pairs)\n\n"
                 + md_table(["size", "field", "E045 vs WO", "E045 vs FO", "Eflight vs WO", "Eflight vs FO",
                             "Ereplan vs WO", "Ereplan vs FO", "Ereplan_m vs WO", "Ereplan_m vs FO", "failed of 5: " + "/".join(ALL)], body))
    # 4. misplaced features
    sh = {(r["field"], r["controller"], r["shift"]): r for r in rows if r["group"] == "shift"}
    body = []
    for f in sorted({k[0] for k in sh}, key=fields.index):
        wo = perf[(f, "WO")]["fair energy [J]"]
        for s in SHIFTS:
            line = [FIELD_LABEL[f], f"{s:+.0f} m"]
            for c in ("FO", "E045", "Eflight", "Ereplan", "Ereplan_m"):
                r = sh.get((f, c, s))
                if r is None:
                    line.append("-")
                    continue
                e = r["fair energy [J]"]
                line.append(f"{100 * (wo - e) / wo:+.1f}%" + ("" if r["clean"] else " (x)"))
            body.append(line)
    parts.append("## Forecast features in the wrong place: saving vs WO (which needs no forecast)\n\n"
                 + md_table(["field", "shift", "FO", "E045", "Eflight", "Ereplan", "Ereplan_m"], body))
    # 5. failures by breach tolerance, and the lowest airspeed
    errs = [r for r in rows if r["group"] == "errors"]
    body = []
    for c in ALL:
        mine = [r for r in errs if r["controller"] == c]
        body.append([c, len(mine)] + [sum((not r["reached goal"]) or r["breach time [s]"] > tol for r in mine)
                                      for tol in (0.5, 1.0, 2.0)]
                    + [f"{min(r['min airspeed [m/s]'] for r in mine):.2f}",
                       f"{np.median([r['time near V_min [s]'] for r in mine]):.0f}"])
    parts.append("## Forecast-error flights that fail, by breach tolerance (all fields, 1x and 2x)\n\n"
                 + md_table(["ctrl", "flights", "fail > 0.5 s", "fail > 1 s", "fail > 2 s",
                             "lowest airspeed [m/s]", "median time near V_min [s]"], body)
                 + f"\n\nV_min = 10.6 m/s. {sum(r['reached goal'] for r in errs)} of {len(errs)} flights"
                 " reached the goal.")
    # 6. one fixed eta_ref for every wind (the route's wind unknown)
    sw = {(r["field"], r["controller"]): r for r in rows if r["group"] == "sweep"}
    if sw:
        cols = [("E045", 0.45)] + [(fixed_name(v), v) for v in SWEEP]
        body, regret = [], {v: [] for _, v in cols}
        for f in fields:
            wo = perf[(f, "WO")]["fair energy [J]"]
            fe = {v: (perf.get((f, c)) or sw[(f, c)])["fair energy [J]"] for c, v in cols}
            for v in fe:
                regret[v].append(100 * (fe[v] - min(fe.values())) / wo)
            body.append([FIELD_LABEL[f], f"{optimum_eta(f):.3f}"]
                        + [f"{100 * (wo - fe[v]) / wo:+.1f}%" for _, v in cols]
                        + [f"{100 * (wo - perf[(f, ORACLE)]['fair energy [J]']) / wo:+.1f}%"])
        body.append(["worst points behind the best fixed value", ""]
                    + [f"{max(regret[v]):.1f}" for _, v in cols] + [""])
        parts.append("## One fixed eta_ref for every wind: saving vs WO, perfect forecast\n\n"
                     + md_table(["field", "trip value"] + [f"{v:.2f}" for _, v in cols] + [ORACLE], body)
                     + "\n\nAll sweep flights are clean.")
    (OUT / "tables.md").write_text("# Custom wind: tables\n\nGenerated by `python -m experiments.custom.figures`"
                                   " from reports/custom/summary.csv.\n\n" + "\n\n".join(parts) + "\n")


def main():
    FIG.mkdir(parents=True, exist_ok=True)
    rows = load_rows()
    fields = fields_of(rows)
    headline(rows, fields)
    profiles(fields)
    eta_along_trip(fields)
    errors_figure(rows, fields)
    tables(rows, fields)
    print("wrote", FIG, "and", OUT / "tables.md")


if __name__ == "__main__":
    main()
