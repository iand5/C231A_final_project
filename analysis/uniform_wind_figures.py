"""Figures and summary table for the uniform-wind report, built from results/open_questions/.

    python -m analysis.uniform_wind_figures

Writes reports/uniform_wind/figures/*.png, reports/uniform_wind/summary.csv (one row per distinct flight,
every metric) and reports/uniform_wind/failures_by_tolerance.csv (forecast-error flights only).
Reads only; nothing under results/ is changed.  Core wind cases are headwind, tailwind, rising_uniform and
sinking_uniform; still air is shown as the reference wherever a figure has one panel per case.
"""
import ast
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analysis.plots import INK, MUTED, _style, color, plot_run
from experiments.open_questions.common import (BASELINES, CONTROLLERS, CORE_CASES, ENERGY, ROOT, Flight,
                                               case_title, forecast_wind, load_log, table_lambda)
from flightlab.wind import cases as wind_cases

OUT = Path("reports/uniform_wind")
FIG = OUT / "figures"
WIND_CASES = tuple(c for c in CORE_CASES if c != "still_air")
TOLERANCES = (0.5, 1.0, 2.0)
KINDS = ("scale", "added", "both")
SUMMARY_TABLES = ("q1", "q2", "q3", "q4", "q6", "q7")     # q5 only re-reads flights from q1, q2, q6
WHY_FIGURES = {"eta": 1, "lambda": 2, "vmin": 3, "rising": 4}
SHORT = {"Baseline_zero_wind_optimized": "baseline (zero-wind plan)",
         "Baseline_wind_optimized": "baseline (wind plan)", "energy": "energy MPC"}
VARIANT_COLORS = ["#6250d6", "#eb6834", "#e34948"]      # eta_ref 0.35, 0.45, 0.6
CASE_COLORS = [INK, "#6250d6", "#e34948", "#008300", "#e87ba4"]


# ---------------------------------------------------------------- reading tables
def _value(text):
    """One CSV cell back to bool / float / dict / None; anything else stays a string."""
    if text == "":
        return ""
    if text in ("True", "False"):
        return text == "True"
    if text.startswith("{"):
        return ast.literal_eval(text)
    try:
        return float(text)
    except ValueError:
        return text


def read_rows(path):
    """Typed rows of a results CSV.  Empty cells stay "", except an empty seed, which is None."""
    with open(path, newline="") as fh:
        rows = [{k: _value(v) for k, v in r.items()} for r in csv.DictReader(fh)]
    for r in rows:
        if "seed" in r:
            r["seed"] = None if r["seed"] == "" else int(r["seed"])
    return rows


def is_error_flight(r):
    return r["seed"] is not None and r["scale"] > 0


def is_core(r):
    return not r["case_kwargs"] and r["case"] in CORE_CASES


def flight(r):
    return Flight.from_row(r)


def log_of(r):
    return load_log(flight(r))


def ok_rows(rows):
    return [r for r in rows if not r["error"]]


# ---------------------------------------------------------------- summary and failure tables
def summary_rows(tables):
    """tables: {question: rows}.  One row per distinct (case, flight label); `question` lists the tables
    holding it, `variant` joins the distinct variant labels it carried, and `forecast` is "perfect" or
    "error" (from seed and scale)."""
    out = {}
    for q, rows in tables.items():
        for r in rows:
            key = (r["case"], flight(r).label())
            if key not in out:
                out[key] = dict(r, question=[q], variant=[r["variant"]] if r["variant"] else [])
                continue
            e = out[key]
            if q not in e["question"]:
                e["question"].append(q)
            if r["variant"] and r["variant"] not in e["variant"]:
                e["variant"].append(r["variant"])
    res = []
    for e in out.values():
        res.append(e | {"question": ";".join(e["question"]), "variant": " | ".join(e["variant"]),
                        "forecast": "error" if is_error_flight(e) else "perfect"})
    return res


def failures_by_tolerance(rows, tolerances=TOLERANCES):
    """Error flights only, per (case, case_kwargs, controller, tolerance): how many failed.  A flight
    fails at tolerance T if it has an error, did not reach the goal, or its longest limit breach exceeds
    T seconds."""
    groups = {}
    for r in rows:
        if is_error_flight(r):
            groups.setdefault((r["case"], str(r["case_kwargs"]), r["controller"]), []).append(r)
    out = []
    for (case, ck, ctrl), rs in groups.items():
        for tol in tolerances:
            bad = sum(bool(r["error"] or not r["reached goal"]
                           or r["longest limit breach [s]"] > tol + 1e-9) for r in rs)
            out.append({"case": case, "case_kwargs": ck, "controller": ctrl, "tolerance [s]": tol,
                        "failures": bad, "flights": len(rs)})
    return out


def write_csv(rows, path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, keys)
        w.writeheader()
        w.writerows(rows)


# ---------------------------------------------------------------- figure helpers
def _save(fig, name):
    FIG.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIG / name, dpi=150, bbox_inches="tight")
    plt.close(fig)
    return FIG / name


def _grid(n, ncols, w, h, **kw):
    nrows = int(np.ceil(n / ncols))
    fig, axs = plt.subplots(nrows, ncols, figsize=(w * ncols, h * nrows), squeeze=False, **kw)
    for ax in axs.ravel()[n:]:
        ax.set_visible(False)
    return fig, axs.ravel()


def _figure_legend(fig, ax_or_axes, ncol, y=-0.01):
    labels = {}
    for ax in np.atleast_1d(ax_or_axes):
        for h, l in zip(*ax.get_legend_handles_labels()):
            labels.setdefault(l, h)
    fig.legend(list(labels.values()), list(labels), loc="upper center", bbox_to_anchor=(0.5, y),
               ncol=ncol, frameon=False, fontsize=9)


def _perfect(rows, **match):
    return [r for r in ok_rows(rows) if r["seed"] is None and not r["case_kwargs"]
            and all(r.get(k) == v for k, v in match.items())]


def _label(ctrl):
    return SHORT.get(ctrl, ctrl)


# ---------------------------------------------------------------- the figures
def figure_runs(q7):
    """run_<case>.png: plot_run, perfect forecast, actuator lag on, three controllers."""
    paths = []
    for case in WIND_CASES + ("still_air",):
        rows = {r["controller"]: r for r in _perfect(q7, case=case, lag=True)}
        logs = {c: log_of(rows[c]) for c in CONTROLLERS if c in rows}
        fig = plot_run(logs, wind_cases.get(case))
        paths.append(_save(fig, f"run_{case}.png"))
    return paths


def figure_lambda(q1):
    cs = ("still_air",) + WIND_CASES
    fig, axs = _grid(len(cs), 3, 4.3, 3.2)
    for ax, case in zip(axs, cs):
        _style(ax)
        for r in _perfect(q1, case=case, controller=ENERGY, variant="updating"):
            c = log_of(r).ctrl
            ax.plot(c["t"], c["lambda"], color=color(ENERGY), lw=1.8, label="lambda (energy MPC)")
        ax.axhline(table_lambda(*forecast_wind(case)), color=INK, ls="--", lw=1, label="speed-to-fly table value")
        ax.set_title(case_title(case), fontsize=10, color=INK, loc="left")
        ax.set_xlabel("time [s]")
    for ax in axs[::3]:
        ax.set_ylabel("lambda [J/m]")
    fig.tight_layout()
    _figure_legend(fig, axs[:len(cs)], 2, y=0.0)
    return _save(fig, "lambda.png")


def figure_eta_ref(q2):
    cs = ("still_air",) + WIND_CASES
    variants = sorted({r["variant"] for r in q2 if r["controller"] == ENERGY},
                      key=lambda v: float(v.split()[-1]))
    vcol = dict(zip(variants, VARIANT_COLORS))
    fig, axs = _grid(len(cs) + 1, 3, 4.3, 3.2)
    for ax, case in zip(axs, cs):
        _style(ax)
        for r in ok_rows(q2):
            if r["case"] != case:
                continue
            log = log_of(r)
            if r["controller"] == ENERGY:
                bad = not r["reached goal"] or not r["within limits"]
                ax.plot(log.s[:, 0], log.s[:, 1], color=vcol[r["variant"]], lw=1.6, ls=":" if bad else "-",
                        label=f"energy MPC, {r['variant'].replace('eta', 'eta_ref')}")
            elif r["controller"] == "Baseline_wind_optimized":
                ax.plot(log.s[:, 0], log.s[:, 1], color=color(r["controller"]), lw=1.2, ls="--",
                        label=_label(r["controller"]))
            ax.plot(*log.goal, "*", color=INK, ms=8)
        ax.set_title(case_title(case), fontsize=10, color=INK, loc="left")
        ax.set_xlabel("distance flown x [m]")
        ax.set_ylabel("altitude [m]")
    ax = axs[len(cs)]
    _style(ax)
    for i, case in enumerate(cs):
        pts = sorted((float(r["variant"].split()[-1]), r["fair energy [J]"], r)
                     for r in ok_rows(q2) if r["case"] == case and r["controller"] == ENERGY)
        ref = next((e for v, e, _ in pts if abs(v - 0.45) < 1e-9), None)
        if not ref:
            continue
        pts_y = [100 * (e / ref - 1) for _, e, _ in pts]
        c = CASE_COLORS[i]
        ax.plot([v for v, _, _ in pts], pts_y, "o-", color=c, lw=1.4, ms=4, label=case_title(case))
        for (v, _, r), y in zip(pts, pts_y):
            if not r["reached goal"] or not r["within limits"]:
                ax.plot([v], [y], "o", mfc="white", mec=c, ms=7)
    ax.axhline(0, color=MUTED, lw=0.6)
    ax.set_title("fair energy vs eta_ref (open circle: failed)", fontsize=10, color=INK, loc="left")
    ax.set_xlabel("eta_ref [-]")
    ax.set_ylabel("fair energy relative to eta_ref 0.45 [%]")
    ax.legend(frameon=False, fontsize=8)
    fig.tight_layout()
    _figure_legend(fig, axs[:len(cs)], 3, y=0.0)
    return _save(fig, "eta_ref.png")


def figure_horizon(q3):
    cs = ("still_air",) + WIND_CASES
    fig, axs = plt.subplots(2, len(cs), figsize=(3.4 * len(cs), 6.2), squeeze=False, sharex=True)
    for j, case in enumerate(cs):
        for ax, key, lab in ((axs[0][j], "fair energy [J]", "fair energy [J]"),
                             (axs[1][j], "solve time max [ms]", "worst solve time [ms]")):
            _style(ax)
            for ctrl in CONTROLLERS:
                pts = sorted((r["controller_kwargs"]["N"], r[key]) for r in ok_rows(q3)
                             if r["case"] == case and r["controller"] == ctrl)
                if pts:
                    ax.plot(*zip(*pts), "o-", color=color(ctrl), lw=1.5, ms=4, label=_label(ctrl))
            ax.set_ylabel(lab)
        axs[0][j].set_title(case_title(case), fontsize=10, color=INK, loc="left")
        axs[1][j].set_xlabel("horizon N [steps]")
        axs[1][j].set_xticks(sorted({r["controller_kwargs"]["N"] for r in q3}))
    fig.tight_layout()
    _figure_legend(fig, axs.ravel(), 3, y=0.0)
    return _save(fig, "horizon.png")


def figure_goal(q4):
    dzs = sorted({r["case_kwargs"]["goal_dz"] for r in q4}, reverse=True)
    fig, axs = plt.subplots(len(WIND_CASES), len(dzs), figsize=(5.6 * len(dzs), 3.0 * len(WIND_CASES)),
                            squeeze=False, sharex=True)
    for i, case in enumerate(WIND_CASES):
        for j, dz in enumerate(dzs):
            ax = axs[i][j]
            _style(ax)
            for r in ok_rows(q4):
                if r["case"] != case or r["case_kwargs"]["goal_dz"] != dz:
                    continue
                log = log_of(r)
                perfect = r["seed"] is None
                c = color(r["controller"])
                ax.plot(log.s[:, 0], log.s[:, 1], color=c, lw=1.7 if perfect else 0.7,
                        alpha=1.0 if perfect else 0.6, label=_label(r["controller"]) if perfect else None)
                if not r["reached goal"] or not r["within limits"]:
                    ax.plot(log.s[-1, 0], log.s[-1, 1], "x", color=c, ms=6)
                ax.plot(*log.goal, "*", color=INK, ms=8)
            ax.set_title(f"{case_title(case)}, goal {dz:+.0f} m", fontsize=10, color=INK, loc="left")
            if j == 0:
                ax.set_ylabel("altitude [m]")
            if i == len(WIND_CASES) - 1:
                ax.set_xlabel("distance flown x [m]")
    fig.tight_layout()
    _figure_legend(fig, axs.ravel(), 3, y=0.0)
    fig.text(0.99, 0.0, "thick: perfect forecast; thin: error seeds; cross: failed flight; star: goal",
             ha="right", fontsize=8, color=MUTED)
    return _save(fig, "goal.png")


def savings_by_scale(rows):
    """Energy saving per (case, kind, scale, baseline): {(case, kind, vs): [(scale, mean, per-seed list,
    pairs clean)]}, tau 30 only; the perfect-forecast point (scale 0) is copied into every kind."""
    from experiments.open_questions.common import savings_all
    sav = savings_all([r for r in rows if r["tau"] == 30.0 and is_core(r)], ("case", "kind", "scale"))
    out = {}
    for s in sav:
        pt = (s["scale"], s["mean saving [%]"], list(s["savings per seed"].values()), s["pairs clean"])
        out.setdefault((s["case"], s["kind"], s["vs"]), []).append(pt)
    for (case, kind, vs), pts in list(out.items()):
        for k2 in KINDS:
            out.setdefault((case, k2, vs), [])
        perfect = [p for p in pts if p[0] == 0]
        if kind != "scale":
            continue
        for k2 in KINDS:
            if k2 != "scale" and not [p for p in out[(case, k2, vs)] if p[0] == 0]:
                out[(case, k2, vs)] += perfect
    return {k: sorted(v) for k, v in out.items()}


def figure_forecast_error(q6):
    data = savings_by_scale(q6)
    cs = ("still_air",) + WIND_CASES
    fig, axs = plt.subplots(len(cs), len(KINDS), figsize=(4.0 * len(KINDS), 2.9 * len(cs)), squeeze=False)
    for i, case in enumerate(cs):
        for j, kind in enumerate(KINDS):
            ax = axs[i][j]
            _style(ax)
            ax.axhline(0, color=MUTED, lw=0.6)
            for vs in BASELINES:
                pts = [p for p in data.get((case, kind, vs), []) if p[3] > 0]
                if pts and any(p[0] > 0 for p in data[(case, kind, vs)]):
                    ax.plot([p[0] for p in pts], [p[1] for p in pts], "o-", color=color(vs), lw=1.6, ms=4,
                            label=f"vs {_label(vs)}")
                    for p in pts:
                        ax.plot([p[0]] * len(p[2]), p[2], "o", color=color(vs), ms=2.5, alpha=0.4, lw=0)
                for p in data.get((case, kind, vs), []):
                    if p[3] == 0 and p[0] > 0:        # every pair at this size had a failed flight
                        ax.plot([p[0]], [0.03 if vs == BASELINES[0] else 0.07], "x", color=color(vs),
                                ms=6, transform=ax.get_xaxis_transform())
            if not any(p[0] > 0 for vs in BASELINES for p in data.get((case, kind, vs), [])):
                ax.text(0.5, 0.5, "not flown\n(scaling a zero forecast changes nothing)", ha="center",
                        va="center", fontsize=8, color=MUTED, transform=ax.transAxes)
            ys = [abs(v) for vs in BASELINES for p in data.get((case, kind, vs), []) if p[3] > 0 for v in p[2]]
            if ys and max(ys) > 200:
                ax.set_yscale("symlog", linthresh=10)
            ax.set_title(f"{case_title(case)}, {kind} errors", fontsize=10, color=INK, loc="left")
            ax.set_xticks([0, 0.5, 1, 2])
            if i == len(cs) - 1:
                ax.set_xlabel("forecast error size (0 = perfect)")
            if j == 0:
                ax.set_ylabel("energy saving [%]")
    fig.tight_layout()
    _figure_legend(fig, axs.ravel(), 2, y=0.0)
    fig.text(0.99, 0.0, "line: mean over clean pairs; dots: seeds; cross: no clean pair; tau = 30 s; symlog axis where range > 200 %",
             ha="right", fontsize=8, color=MUTED)
    return _save(fig, "forecast_error.png")


def figure_failures(fail_rows):
    cs = ("still_air",) + WIND_CASES
    fig, axs = plt.subplots(1, len(TOLERANCES), figsize=(4.6 * len(TOLERANCES), 3.6), squeeze=False,
                            sharey=True)
    w = 0.26
    for ax, tol in zip(axs[0], TOLERANCES):
        _style(ax)
        for k, ctrl in enumerate(CONTROLLERS):
            ys = []
            for case in cs:
                m = [r for r in fail_rows if r["case"] == case and r["case_kwargs"] in ("{}", {})
                     and r["controller"] == ctrl and r["tolerance [s]"] == tol]
                ys.append(m[0]["failures"] if m else 0)
            xs = np.arange(len(cs)) + (k - 1) * w
            ax.bar(xs, ys, w, color=color(ctrl), label=_label(ctrl))
            for x, y in zip(xs, ys):
                ax.annotate(f"{y}", (x, y), xytext=(0, 2), textcoords="offset points", ha="center",
                            fontsize=7, color=INK)
        ax.set_xticks(range(len(cs)), [case_title(c).replace(" ", "\n", 1) for c in cs], fontsize=8)
        ax.set_title(f"breach tolerance {tol:g} s", fontsize=10, color=INK, loc="left")
    axs[0][0].set_ylabel("failed forecast-error flights")
    n = {r["flights"] for r in fail_rows if r["case_kwargs"] in ("{}", {}) and r["case"] in cs}
    fig.tight_layout()
    _figure_legend(fig, axs[0], 3, y=0.0)
    fig.text(0.99, 0.0, f"per case and controller: {min(n)}-{max(n)} flights (still air flies fewer)"
             if n else "", ha="right", fontsize=8, color=MUTED)
    return _save(fig, "forecast_error_failures.png")


def figure_stability(q7):
    cs = ("still_air",) + WIND_CASES
    fig, axs = plt.subplots(2, len(cs), figsize=(3.6 * len(cs), 6.0), squeeze=False, sharex="col")
    for j, case in enumerate(cs):
        for ax in axs[:, j]:
            _style(ax)
        for r in ok_rows(q7):
            if r["case"] != case or r["case_kwargs"]:
                continue
            log = log_of(r)
            kw = dict(color=color(r["controller"]), ls="-" if r["lag"] else "--", lw=1.3,
                      label=f"{_label(r['controller'])}, lag {'on' if r['lag'] else 'off'}")
            axs[0][j].plot(log.t, log.s[:, 2], **kw)
            axs[1][j].plot(log.t, log.s[:, 1], **kw)
        axs[0][j].set_title(case_title(case), fontsize=10, color=INK, loc="left")
        axs[1][j].set_xlabel("time [s]")
    axs[0][0].set_ylabel("airspeed V [m/s]")
    axs[1][0].set_ylabel("altitude z [m]")
    fig.tight_layout()
    _figure_legend(fig, axs[0], 3, y=0.0)
    return _save(fig, "stability.png")


def copy_why(src=ROOT / "why"):
    import shutil
    paths = []
    FIG.mkdir(parents=True, exist_ok=True)
    for name, n in WHY_FIGURES.items():
        shutil.copyfile(src / f"{name}.png", FIG / f"why_{n}.png")
        paths.append(FIG / f"why_{n}.png")
    return paths


# ---------------------------------------------------------------- main
def main():
    tables = {q: read_rows(ROOT / q / "table.csv") for q in SUMMARY_TABLES}
    write_csv(summary_rows(tables), OUT / "summary.csv")
    q6 = tables["q6"]
    fail = failures_by_tolerance(q6)
    write_csv(fail, OUT / "failures_by_tolerance.csv")
    paths = figure_runs(tables["q7"])
    paths += [figure_lambda(tables["q1"]), figure_eta_ref(tables["q2"]), figure_horizon(tables["q3"]),
              figure_goal(tables["q4"]), figure_forecast_error(q6), figure_failures(fail),
              figure_stability(tables["q7"])]
    paths += copy_why()
    for p in paths:
        print("wrote", p)
    print("wrote", OUT / "summary.csv", OUT / "failures_by_tolerance.csv")


if __name__ == "__main__":
    main()
