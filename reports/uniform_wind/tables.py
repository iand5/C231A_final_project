"""LaTeX tables for the uniform-wind report and summary, built from results/open_questions/.

    python reports/uniform_wind/tables.py

Writes one tabular per file to reports/uniform_wind/tables/<name>.tex (the report \\input's them) and
prints the numbers the text quotes that are in no table.  Reads only: the Q1-Q7 and why CSVs and, for
the headline and goal tables, the cached flight logs of the Q1 perfect-forecast flights.

Savings are the energy MPC's fair-energy saving against one baseline [%], positive = the energy MPC used
less, averaged over the seeds where both flights are clean (reached the goal, within limits with the
0.5 s tolerance, no error).  Cells are "mean (clean pairs; baseline failures/energy failures)"; a
perfect-forecast cell with no failure shows the single value only.
"""
import math
import sys
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT_DIR))

import numpy as np  # noqa: E402

from analysis.uniform_wind_figures import read_rows  # noqa: E402
from experiments.open_questions import why  # noqa: E402
from experiments.open_questions.common import (BASELINES, CONTROLLERS, CORE_CASES, ENERGY,  # noqa: E402
                                               EXTRA_CASES, ROOT, Flight, case_title, failed, load_log)
from flightlab.model import params as P  # noqa: E402

OUT = ROOT_DIR / "reports" / "uniform_wind" / "tables"
ZW, WO = BASELINES
COL = {ZW: "Baseline, zero-wind speed", WO: "Baseline, measured-wind speed", ENERGY: "Energy MPC"}
ALL_CASES = [(c, ()) for c in CORE_CASES] + list(EXTRA_CASES)
WIND_CASES = [c for c in CORE_CASES if c != "still_air"]


# ---------------------------------------------------------------- helpers
def ck(v):
    """case_kwargs (dict, '' or pairs) -> sorted pairs."""
    return tuple(sorted(v.items())) if isinstance(v, dict) else tuple(v or ())


def title(case, kwargs=()):
    return case_title(case, kwargs)


def f(v, n=0, sign=False):
    if v is None or v == "" or (isinstance(v, float) and math.isnan(v)):
        return "--"
    s = f"{v:+.{n}f}" if sign else f"{v:.{n}f}"
    return s.replace("-", "$-$")


OUTLIER_GAP = 5.0          # [percentage points] mean vs median of the per-seed savings
NEG_BASE_MAX = 0.25        # largest share of clean pairs with baseline fair energy <= 0 that still gets a %
DAGGERED = []              # (table, cell text) of every cell that got a dagger, for the end-of-run print


def outlier_driven(s):
    """True when one or two seeds dominate the mean: mean and median of the per-seed savings differ by more
    than OUTLIER_GAP points (needs at least 2 clean pairs)."""
    v = list((s.get("savings per seed") or {}).values())
    return len(v) >= 2 and abs(float(np.mean(v)) - float(np.median(v))) > OUTLIER_GAP


DDAGGERED = {}             # {table: [note]} for cells that left negative-baseline pairs out of the %


def neg_note_file(table):
    """Caption sentence for the double-dagger cells of one table ("" if none); written to
    tables/ddag_notes.tex (as \\ddagnote{<table>}) so the caption lists exactly the cells marked."""
    notes = DDAGGERED.get(table)
    if not notes:
        return ""
    return ("$^\\ddagger$\\,Cells with such pairs left out (energy MPC's extra fair energy over all clean "
            "pairs): " + "; ".join(notes) + ".")


def cell(s, perfect=False, flag=None, where=None):
    """One saving row of a savings CSV -> table cell, "mean (clean pairs; baseline failures/energy failures)".

    A percentage needs a positive baseline fair energy.  If more than NEG_BASE_MAX of the clean pairs have
    baseline fair energy <= 0 the cell reads "not meaningful (energy MPC +X J)", X = mean energy-MPC minus
    baseline fair energy over all clean pairs.  If some do, but no more than NEG_BASE_MAX of them, the cell
    shows the mean over the others, marked with a double dagger,
    and the note (where, how many pairs left out, X over all clean pairs) goes to DDAGGERED[table] for the
    caption.  flag ("<table> ..."): also mark a dagger when outlier_driven(s); used for the Q6 tables.
    A perfect-forecast cell with one clean pair and no failure shows the bare value."""
    if s is None:
        return "not flown"
    m, n = s["mean saving [%]"], int(s["pairs clean"])
    b, e = int(s["baseline failures"]), int(s["energy failures"])
    neg = int(s.get("pairs negative baseline") or 0)
    extra_j = s.get("mean extra energy [J]")
    if not n:
        v = "--"
    elif neg > NEG_BASE_MAX * n:
        v = f"not meaningful (energy MPC {f(extra_j, 0, sign=True)} J)"
    else:
        v = f(m, 2, sign=True)
        marks = ""
        if flag and outlier_driven(s):
            marks += "\\dagger"
            DAGGERED.append((flag, v, n))
        if neg:
            marks += "\\ddagger"
            table = (flag or "untagged").split()[0]
            DDAGGERED.setdefault(table, []).append(
                f"{where or flag}, {neg} of {n} pairs left out, energy MPC {f(extra_j, 0, sign=True)} J")
        if marks:
            v += f"$^{{{marks}}}$"
    if perfect and n == 1 and b == 0 and e == 0:
        return v
    return f"{v} ({n}; {b}/{e})"


def tabular(path, spec, header, rows, groups=()):
    """Write a booktabs tabular.  groups: row indices before which a \\midrule goes."""
    lines = [f"\\begin{{tabular}}{{{spec}}}", "\\toprule", " & ".join(header) + r" \\", "\\midrule"]
    for i, r in enumerate(rows):
        if i in groups:
            lines.append("\\midrule")
        lines.append(" & ".join(r) + r" \\")
    lines += ["\\bottomrule", "\\end{tabular}", ""]
    (OUT / f"{path}.tex").write_text("\n".join(lines), encoding="utf-8")


def index(rows, *keys):
    out = {}
    for r in rows:
        out[tuple(ck(r[k]) if k == "case_kwargs" else r[k] for k in keys)] = r
    return out


def q(name, file="table"):
    return read_rows(ROOT / name / f"{file}.csv")


# ---------------------------------------------------------------- 1: headline per case
def perfect_q1():
    """{(case, case_kwargs, controller): row} for the Q1 perfect-forecast flights (energy: updating)."""
    out = {}
    for r in q("q1"):
        if r["seed"] is None and r["variant"] in ("", "updating"):
            out[(r["case"], ck(r["case_kwargs"]), r["controller"])] = r
    return out


def log_numbers(row):
    log = load_log(Flight.from_row(row))
    V, thr = why._flown_cruise(log)
    z = log.s[:, 1]
    x_end, z_end = float(log.s[-1, 0]), float(log.s[-1, 1])
    gap = float(log.goal[0] - x_end)
    half = P.R_G / 2 + P.CONE_SLOPE * max(gap, 0.0)
    return {"cruise V": V, "cruise throttle": thr, "drift": why._drift(log), "z max": float(z.max()),
            "z min": float(z.min()), "gap x": gap, "cone half": half,
            "cone margin": half - abs(z_end - log.goal[1])}


def headline(q1p, sav1):
    for case in CORE_CASES:
        rs = {c: q1p[(case, (), c)] for c in CONTROLLERS}
        ln = {c: log_numbers(rs[c]) for c in CONTROLLERS}
        sv = {b: sav1.get((case, (), "perfect", "updating", b)) for b in BASELINES}
        def row(label, fn):
            return [label] + [fn(c) for c in CONTROLLERS]
        rows = [
            row("Fair energy [J]", lambda c: f(rs[c]["fair energy [J]"])),
            row("Battery energy [J]", lambda c: f(rs[c]["battery energy [J]"])),
            row("Fair energy per meter [J/m]", lambda c: f(rs[c]["fair energy per meter [J/m]"], 3)),
            row("Energy MPC saving vs this baseline [\\%]",
                lambda c: "" if c == ENERGY else cell(sv[c], perfect=True)),
            row("Flight time [s]", lambda c: f(rs[c]["time [s]"], 1)),
            row("Cruise airspeed, median [m/s]", lambda c: f(ln[c]["cruise V"], 2)),
            row("Cruise throttle, median [-]", lambda c: f(ln[c]["cruise throttle"], 3)),
            row("Altitude change in cruise [m]", lambda c: f(ln[c]["drift"], 1, sign=True)),
            row("Lowest / highest altitude [m]",
                lambda c: f"{f(ln[c]['z min'], 1)} / {f(ln[c]['z max'], 1)}"),
            row("Final altitude error [m]", lambda c: f(rs[c]["final altitude error [m]"], 2, sign=True)),
            row("Lowest airspeed [m/s]", lambda c: f(rs[c]["min airspeed [m/s]"], 2)),
            row("Solve time, mean / worst [ms]",
                lambda c: f"{f(rs[c]['solve time mean [ms]'])} / {f(rs[c]['solve time max [ms]'])}"),
            row("Failed solves", lambda c: f(rs[c]["solver failures"])),
            row("Clean (goal reached, within limits)", lambda c: "yes" if not failed(rs[c]) else "no"),
        ]
        tabular(f"headline_{case}", "lrrr", [""] + [COL[c] for c in CONTROLLERS], rows)


def extra(q1p, sav1):
    rows = []
    for case, kw in EXTRA_CASES:
        rs = {c: q1p[(case, kw, c)] for c in CONTROLLERS}
        e = rs[ENERGY]
        rows.append([title(case, kw)] + [f(rs[c]["fair energy [J]"]) for c in CONTROLLERS]
                    + [cell(sav1.get((case, kw, "perfect", "updating", b)), perfect=True) for b in BASELINES]
                    + [f(log_numbers(e)["cruise V"], 2), f(e["final altitude error [m]"], 1, sign=True),
                       f(e["lambda mean [J/m]"], 2)])
    tabular("extra", "lrrrrrrrr",
            ["Case", "Fair, ZW [J]", "Fair, WO [J]", "Fair, E [J]", "Saved vs ZW [\\%]", "Saved vs WO [\\%]",
             "E cruise V [m/s]", "E final alt.\\ err.\\ [m]", "E $\\lambda$ mean [J/m]"], rows)


def goal_geometry(q1p):
    rows = []
    for case, kw in ALL_CASES:
        r = q1p[(case, kw, ENERGY)]
        g = log_numbers(r)
        rows.append([title(case, kw), f(r["final distance to goal [m]"], 1), f(g["gap x"], 1),
                     f(r["final altitude error [m]"], 1, sign=True), f(g["cone half"], 1),
                     f(g["cone margin"], 1)])
    tabular("goal_geometry", "lrrrrr",
            ["Energy MPC, perfect forecast", "Final distance [m]", "$x_G - x$ at stop [m]",
             "$z - z_G$ at stop [m]", "Cone half-height there [m]", "Margin to cone edge [m]"], rows,
            groups=(len(CORE_CASES),))


# ---------------------------------------------------------------- Q1 lambda
def q1_tables(q1p, sav1):
    variants = ("updating", "fixed 5.11", "fixed forecast")
    rows = []
    for case, kw in ALL_CASES:
        e = q1p[(case, kw, ENERGY)]
        tab = why.table_lambda(*why.forecast_wind(case, kw))
        rows.append([title(case, kw), f(tab, 2), f(e["lambda mean [J/m]"], 2)]
                    + [cell(sav1.get((case, kw, "perfect", v, b)), perfect=True)
                       if (case, kw, "perfect", v, b) in sav1 else "--"
                       for b in BASELINES for v in variants])
    tabular("q1_perfect", "lrrrrrrrr",
            ["Case", "Table $\\lambda$", "$\\lambda$ mean (whole flight)", "upd.", "5.11", "table", "upd.", "5.11", "table"],
            rows, groups=(len(CORE_CASES),))
    rows = []
    for case in WIND_CASES:
        for b in BASELINES:
            rows.append([title(case) if b == ZW else "", "ZW" if b == ZW else "WO"]
                        + [cell(sav1.get((case, (), "scale error", v, b)))
                           for v in variants + ("oracle",)])
    tabular("q1_error", "llrrrr", ["Case", "vs", "updating", "fixed 5.11", "fixed table", "fixed oracle"], rows,
            groups=tuple(range(2, len(rows), 2)))


# ---------------------------------------------------------------- Q2 eta_ref
def q2_table():
    rows_t, sav = q("q2"), index(q("q2", "savings"), "case", "variant", "vs")
    t = {(r["case"], r["variant"]): r for r in rows_t if r["controller"] == ENERGY}
    rows, groups = [], []
    for case in CORE_CASES:
        groups.append(len(rows))
        ref = t[(case, "eta 0.45")]["fair energy [J]"]
        for v in ("eta 0.35", "eta 0.45", "eta 0.6"):
            r = t[(case, v)]
            ch = 100 * (r["fair energy [J]"] - ref) / ref
            rows.append([title(case) if v == "eta 0.35" else "", v.split()[1], f(r["fair energy [J]"]),
                         "" if v == "eta 0.45" else f(ch, 1, sign=True), f(r["max |z - z_G| [m]"], 1),
                         f(r["final altitude error [m]"], 1, sign=True), "no" if failed(r) else "yes"]
                        + [cell(sav.get((case, v, b)), perfect=True) for b in BASELINES])
    tabular("q2", "llrrrrlrr", ["Case", "$\\eta_{ref}$", "Fair [J]", "vs 0.45 [\\%]", "max $|z-z_G|$ [m]",
                                "Final alt.\\ err.\\ [m]", "Clean", "Saved vs ZW [\\%]", "Saved vs WO [\\%]"],
            rows, groups=groups[1:])


# ---------------------------------------------------------------- Q3 horizon
def q3_table():
    rows_t, sav = q("q3"), index(q("q3", "savings"), "case", "variant", "vs")
    t = {(r["case"], r["variant"], r["controller"]): r for r in rows_t}
    rows, groups = [], []
    for case in CORE_CASES:
        groups.append(len(rows))
        for n in ("N 10", "N 20", "N 40"):
            e = t[(case, n, ENERGY)]
            rows.append([title(case) if n == "N 10" else "", n.split()[1]]
                        + [f(t[(case, n, c)]["fair energy [J]"]) for c in CONTROLLERS]
                        + [cell(sav.get((case, n, b)), perfect=True) for b in BASELINES]
                        + [f(e["solve time mean [ms]"]), f(e["solve time max [ms]"]),
                           f(e["solver failures"])])
    tabular("q3", "llrrrrrrrr", ["Case", "$N$", "Fair ZW [J]", "Fair WO [J]", "Fair E [J]", "Saved vs ZW [\\%]",
                                 "Saved vs WO [\\%]", "E solve mean [ms]", "E worst [ms]", "E failed solves"],
            rows, groups=groups[1:])


# ---------------------------------------------------------------- Q4 goal altitude
def q4_table():
    rows_t, sav = q("q4"), index(q("q4", "savings"), "case", "goal_dz", "forecast", "vs")
    rows, groups = [], []
    for case in CORE_CASES:
        groups.append(len(rows))
        for dz in (30.0, -30.0):
            for fc in ("perfect", "error"):
                sel = [r for r in rows_t if r["case"] == case and r["goal_dz"] == dz
                       and (r["seed"] is None) == (fc == "perfect")]
                clean = {c: f"{sum(not failed(r) for r in sel if r['controller'] == c)}/"
                            f"{sum(r['controller'] == c for r in sel)}" for c in CONTROLLERS}
                e = [r for r in sel if r["controller"] == ENERGY]
                err = f(e[0]["final altitude error [m]"], 1, sign=True) if fc == "perfect" else ""
                rows.append([title(case) if (dz, fc) == (30.0, "perfect") else "", f"{dz:+.0f}", fc]
                            + [clean[c] for c in CONTROLLERS]
                            + [cell(sav.get((case, dz, fc, b)), perfect=fc == "perfect") for b in BASELINES]
                            + [err])
    tabular("q4", "lllrrrrrr", ["Case", "Goal [m]", "Forecast", "Clean ZW", "Clean WO", "Clean E",
                                "Saved vs ZW [\\%]", "Saved vs WO [\\%]", "E final alt.\\ err.\\ [m]"],
            rows, groups=groups[1:])


# ---------------------------------------------------------------- Q5 cost vs metric
def q5_table():
    t = {}
    for r in q("q5"):
        if r["source"] == "q1" and r["seed"] is None and r["variant"] in ("", "updating"):
            t[(r["case"], ck(r["case_kwargs"]), r["controller"])] = r
    rows = []
    for case, kw in ALL_CASES:
        e, b = t[(case, kw, ENERGY)], t[(case, kw, WO)]
        rows.append([title(case, kw), f(e["battery energy [J]"]), f(e["fair energy [J]"]),
                     f(e["battery - fair [J]"], 0, sign=True), f(e["final altitude error [m]"], 1, sign=True),
                     f(e["time near V_min [s]"], 1), f(b["time near V_min [s]"], 1),
                     f(e["energy after plan passes goal [J]"]), f(b["energy after plan passes goal [J]"])])
    tabular("q5", "lrrrrrrrr", ["Case", "E battery [J]", "E fair [J]", "battery $-$ fair [J]",
                                "E final alt.\\ err.\\ [m]", "E near $V_{min}$ [s]", "WO near $V_{min}$ [s]",
                                "E after window passes goal [J]", "WO same [J]"],
            rows, groups=(len(CORE_CASES),))


# ---------------------------------------------------------------- Q6 forecast error
def q6_tables():
    sav = index(q("q6", "savings"), "case", "case_kwargs", "kind", "scale", "tau", "vs")
    for b, name in ((ZW, "q6_zw"), (WO, "q6_wo")):
        rows, groups = [], []
        for case in CORE_CASES:
            groups.append(len(rows))
            for kind in ("scale", "added", "both"):
                if case == "still_air" and kind != "added":
                    continue
                cells = [cell(sav.get((case, (), "scale", 0.0, 30.0, b)), perfect=True, flag=name,
                              where=f"{title(case)} perfect")]
                cells += [cell(sav.get((case, (), kind, s, 30.0, b)), flag=f"{name} {case} {kind} x{s:g}",
                               where=f"{title(case)} {kind} $\\times${s:g}")
                          for s in (0.5, 1.0, 2.0)]
                rows.append([title(case) if len(rows) == groups[-1] else "", kind] + cells)
        tabular(name, "llrrrr", ["Case", "Error kind", "perfect", "$\\times 0.5$", "$\\times 1$", "$\\times 2$"],
                rows, groups=groups[1:])
    rows = []
    for case in CORE_CASES:
        for b in BASELINES:
            rows.append([title(case) if b == ZW else "", "ZW" if b == ZW else "WO"]
                        + [cell(sav.get((case, (), "both", 1.0, tau, b)), flag=f"q6_tau {case} {b} tau {tau:g}",
                                where=f"{title(case)} vs {'ZW' if b == ZW else 'WO'}, $\\tau$ = {tau:g} s")
                           for tau in (10.0, 30.0, 120.0)])
    tabular("q6_tau", "llrrr", ["Case", "vs", "$\\tau$ = 10 s", "$\\tau$ = 30 s", "$\\tau$ = 120 s"], rows,
            groups=tuple(range(2, len(rows), 2)))
    rows = []
    for case, kw in EXTRA_CASES:
        vs = lambda b: "ZW" if b == ZW else "WO"
        rows.append([title(case, kw)]
                    + [cell(sav.get((case, kw, "scale", 0.0, 30.0, b)), perfect=True,
                            flag=f"q6_extra {case} {kw} perfect {b}", where=f"{title(case, kw)} perfect vs {vs(b)}")
                       for b in BASELINES]
                    + [cell(sav.get((case, kw, "both", 1.0, 30.0, b)),
                            flag=f"q6_extra {case} {kw} both x1 {b}", where=f"{title(case, kw)} both $\\times$1 vs {vs(b)}")
                       for b in BASELINES])
    tabular("q6_extra", "lrrrr", ["Case", "Perfect, vs ZW", "Perfect, vs WO", "Both $\\times 1$, vs ZW",
                                  "Both $\\times 1$, vs WO"], rows)
    fails = read_rows(ROOT_DIR / "reports" / "uniform_wind" / "failures_by_tolerance.csv")
    t = {(r["case"], ck(r["case_kwargs"]), r["controller"], r["tolerance [s]"]): r for r in fails}
    rows = []
    for case, kw in ALL_CASES:
        n = int(t[(case, kw, ENERGY, 0.5)]["flights"])
        rows.append([title(case, kw), str(n)]
                    + [" / ".join(str(int(t[(case, kw, c, tol)]["failures"])) for tol in (0.5, 1.0, 2.0))
                       for c in CONTROLLERS])
    tabular("q6_fail", "lrrrr", ["Case", "Error flights each", "ZW", "WO", "E"], rows, groups=(len(CORE_CASES),))


# ---------------------------------------------------------------- Q7 stability
def q7_table():
    rows_t, sav = q("q7"), index(q("q7", "savings"), "case", "lag", "vs")
    t = {(r["case"], r["lag"], r["controller"]): r for r in rows_t}
    rows, groups = [], []
    for case in CORE_CASES:
        groups.append(len(rows))
        for lag in (True, False):
            rs = {c: t[(case, lag, c)] for c in CONTROLLERS}
            rows.append([title(case) if lag else "", "on" if lag else "off"]
                        + [f(rs[c]["std V, 2nd half [m/s]"], 3) for c in CONTROLLERS]
                        + [f(rs[ENERGY]["std z, 2nd half [m]"], 2), f(rs[ENERGY]["V oscillations, 2nd half"]),
                           f(rs[ENERGY]["fair energy [J]"])]
                        + [cell(sav.get((case, lag, b)), perfect=True) for b in BASELINES])
    tabular("q7", "llrrrrrrrr", ["Case", "Lag", "std $V$ ZW", "std $V$ WO", "std $V$ E", "std $z$ E [m]",
                                 "E $V$ swings", "E fair [J]", "Saved vs ZW [\\%]", "Saved vs WO [\\%]"],
            rows, groups=groups[1:])


# ---------------------------------------------------------------- why
def why_tables():
    eta = q("why", "eta")
    rows = [[title(r["case"]), f(r["best speed [m/s]"], 1), f(r["level throttle at best speed [-]"], 3),
             f(r["eta at best speed [-]"], 4), f(r["eta at flown cruise point [-]"], 3),
             f"{f(r['drift before end (eta 0.45) [m]'], 1, True)} / {f(r['drift before end (eta matched) [m]'], 1, True)}",
             f"{f(r['max |z - z_G| (eta 0.45) [m]'], 1)} / {f(r['max |z - z_G| (eta matched) [m]'], 1)}",
             f"{f(r['fair energy (eta 0.45) [J]'])} / {f(r['fair energy (eta matched) [J]'])}",
             f(r["fair energy (Baseline_wind_optimized) [J]"]),
             " / ".join(f(100 * (r["fair energy (Baseline_wind_optimized) [J]"] - r[k])
                          / r["fair energy (Baseline_wind_optimized) [J]"], 2, True)
                        for k in ("fair energy (eta 0.45) [J]", "fair energy (eta matched) [J]")),
             "yes" if r["clean (eta 0.45)"] and r["clean (eta matched)"] else "no"] for r in eta]
    tabular("why_eta", "lrrrrrrrrrl", ["Case", "Best $V$", "Level thr.", "$\\eta$ there", "$\\eta$ flown (0.45)",
                                     "Drift 0.45 / matched [m]", "max $|z-z_G|$ [m]", "Fair 0.45 / matched [J]",
                                     "WO fair [J]", "Saved vs WO [\\%]", "Clean"], rows)
    lam = [r for r in q("why", "lambda") if r["source"] == "this run"]
    rows = [[r["case"], f(r["table [J/m]"], 2), f(r["plan e/m [J/m]"], 2), f(r["plan vs table [%]"], 1, True),
             f(r["flown fair e/m in cruise [J/m]"], 2), f(r["plan end z - start z [m]"], 2, True),
             f(r["plan end V - start V [m/s]"], 2, True), f(r["plan end gamma [deg]"], 1)] for r in lam]
    tabular("why_lambda", "lrrrrrrr", ["Case", "Table [J/m]", "Plan e/m [J/m]", "Plan vs table [\\%]",
                                       "Flown e/m [J/m]", "Plan $\\Delta z$ [m]", "Plan $\\Delta V$ [m/s]",
                                       "Plan end $\\gamma_a$ [deg]"], rows, groups=(len(CORE_CASES),))
    vm = q("why", "vmin")
    rows = [[r["case"], f(r["best speed [m/s]"], 1), f(r["best - limit [m/s]"], 1, True),
             f(r["cruise airspeed [m/s]"], 2), f(r["first near V_min [s]"], 1), f(r["window passes goal [s]"], 1),
             f"{f(r['time near V_min before window [s]'], 1)} / {f(r['time near V_min after window [s]'], 1)}",
             r["verdict"].replace("V_min", "$V_{min}$")] for r in vm]
    tabular("why_vmin", "lrrrrrrl", ["Case", "Best $V$", "Best $-$ limit", "Cruise $V$", "First near $V_{min}$ [s]",
                                     "Window at goal [s]", "Near $V_{min}$ before / after [s]", "Verdict"],
            rows, groups=(len(CORE_CASES),))
    ri = q("why", "rising")
    rows = [[r["flight"].replace("_", "\\_"), f(r["battery energy [J]"]), f(r["fair energy [J]"]),
             f(r["peak altitude [m]"], 1), f(r["x at peak [m]"]), f(r["mean throttle to peak [-]"], 3),
             f(r["median marginal eff, powered, to peak [-]"], 3), f(r["final altitude error [m]"], 1, True)]
            for r in ri]
    tabular("why_rising", "lrrrrrrr", ["Flight", "Battery [J]", "Fair [J]", "Peak $z$ [m]", "$x$ at peak [m]",
                                        "Mean thr.\\ to peak", "Median $\\eta$ powered", "Final alt.\\ err.\\ [m]"],
            rows)


# ---------------------------------------------------------------- follow-up: eta_ref from the forecast
def eta_forecast_table():
    """Savings of the energy MPC at eta_ref 0.45 and at the forecast eta_ref, against each baseline."""
    sav = index(q("eta_forecast", "savings"), "case", "case_kwargs", "kind", "scale", "variant", "vs")
    eta = {(r["case"], ck(r["case_kwargs"])): r["eta_ref [-]"] for r in q("eta_forecast", "eta")}
    rows, groups = [], []
    for case, kw in ALL_CASES:
        groups.append(len(rows))
        kind = "added" if case == "still_air" else "both"
        sets = [("perfect", "scale", 0.0)] + [(f"{kind} $\\times${s:g}", kind, s)
                                             for s in ((1.0,) if (case, kw) in EXTRA_CASES else (1.0, 2.0))]
        for label, k, sc in sets:
            cells = []
            for b in BASELINES:
                for v in ("eta 0.45", "eta forecast"):
                    cells.append(cell(sav.get((case, kw, k, sc, v, b)), perfect=(sc == 0.0),
                                      flag=f"eta_forecast {case} {kw} {label} {v} {b}",
                                      where=f"{title(case, kw)} {label}, {v}, vs {'ZW' if b == ZW else 'WO'}"))
            rows.append([title(case, kw) if len(rows) == groups[-1] else "",
                         f(eta[(case, kw)], 3) if len(rows) == groups[-1] else "", label] + cells)
    tabular("eta_forecast", "lrlrrrr", ["Case", "$\\eta_{\\mathrm{ref}}$", "Forecast", "vs ZW, 0.45",
                                         "vs ZW, forecast", "vs WO, 0.45", "vs WO, forecast"], rows,
            groups=groups[1:])
    t = q("eta_forecast")
    for v in ("eta 0.45", "eta forecast"):
        e = [r for r in t if r["controller"] == ENERGY and r["variant"] == v]
        print(f"eta_forecast {v}: clean {sum(not failed(r) for r in e)} of {len(e)}")
    wo = {(r["case"], ck(r["case_kwargs"]), r["kind"], r["scale"], r["seed"]): r for r in t
          if r["controller"] == WO}
    for v in ("eta 0.45", "eta forecast"):
        w = n = 0
        for r in t:
            if r["controller"] == ENERGY and r["variant"] == v and not failed(r):
                b = wo[(r["case"], ck(r["case_kwargs"]), r["kind"], r["scale"], r["seed"])]
                if not failed(b):
                    n += 1
                    w += r["fair energy [J]"] < b["fair energy [J]"]
        print(f"eta_forecast {v}: beats WO in {w} of {n} clean pairs")
    for r in t:
        if r["case"] == "headwind" and r["scale"] == 2.0 and r["controller"] == ENERGY:
            print(f"eta_forecast headwind both x2 seed {r['seed']} {r['variant']}: clean {not failed(r)}, "
                  f"time below V_min {r['time below V_min [s]']:.2f} s, longest breach "
                  f"{r['longest limit breach [s]']:.2f} s")
    for r in t:
        if r["controller"] == ENERGY and r["seed"] is None:
            print(f"eta_forecast perfect {r['case']} {r['case_kwargs']} {r['variant']}: final altitude error "
                  f"{r['final altitude error [m]']:+.1f} m, fair energy {r['fair energy [J]']:.0f} J")


# ---------------------------------------------------------------- follow-up: the corner in d (d_eps)
def corner_table():
    """d_eps 1 m (today) vs 10 m: solver work near the goal, clean flights, energy, saving against WO."""
    t = q("corner")
    sav = index(q("corner", "savings"), "case", "case_kwargs", "kind", "scale", "variant", "vs")
    V = ("corner 1 m", "corner 10 m")
    E = [r for r in t if r["controller"] == ENERGY]
    clean = lambda r: not failed(r)
    rows, groups = [], []
    for case, kw in ALL_CASES:
        groups.append(len(rows))
        for label, k, sc in (("perfect", "scale", 0.0), ("both $\\times$1", "both", 1.0)):
            g = {v: sorted((r for r in E if r["case"] == case and ck(r["case_kwargs"]) == kw and r["kind"] == k
                            and r["scale"] == sc and r["variant"] == v), key=lambda r: r["seed"] or 0) for v in V}
            med = [f(float(np.nanmedian([r["median iterations near goal [-]"] for r in g[v]]))) for v in V]
            worst = [f(float(np.nanmax([r["worst solve near goal [ms]"] for r in g[v]]))) for v in V]
            cl = [str(sum(map(clean, g[v]))) for v in V]
            d = [b["fair energy [J]"] - a["fair energy [J]"] for a, b in zip(*(g[v] for v in V))]
            rows.append([title(case, kw) if len(rows) == groups[-1] else "", label,
                         f"{med[0]} / {med[1]}", f"{worst[0]} / {worst[1]}", f"{cl[0]} / {cl[1]} of {len(g[V[0]])}",
                         f(float(np.mean(d)), 0, sign=True)]
                        + [cell(sav.get((case, kw, k, sc, v, WO)), perfect=(sc == 0.0),
                                flag=f"corner {case} {kw} {label} {v}", where=f"{title(case, kw)} {label}, {v}")
                           for v in V])
    tabular("corner", "llrrrrrr", ["Case", "Forecast", "Iterations near goal", "Worst solve near goal [ms]",
                                   "Clean", "Fair 10 m $-$ 1 m [J]", "vs WO, 1 m", "vs WO, 10 m"], rows,
            groups=groups[1:])
    for v in V:
        rs = [r for r in E if r["variant"] == v]
        print(f"corner {v}: median iterations before {np.nanmedian([r['median iterations before [-]'] for r in rs]):.0f}"
              f" / near goal {np.nanmedian([r['median iterations near goal [-]'] for r in rs]):.0f}; worst near-goal "
              f"solve {np.nanmax([r['worst solve near goal [ms]'] for r in rs]):.0f} ms; near-goal solves > 500 ms "
              f"{sum(r['solves near goal > 500 ms'] for r in rs)}; solver failures {sum(r['solver failures'] for r in rs)}"
              f"; clean {sum(map(clean, rs))} of {len(rs)}")
    pairs = {}
    for r in E:
        pairs.setdefault((r["case"], ck(r["case_kwargs"]), r["kind"], r["scale"], r["seed"]), {})[r["variant"]] = r
    d = [p[V[1]]["fair energy [J]"] - p[V[0]]["fair energy [J]"] for p in pairs.values()]
    flips = [k for k, p in pairs.items() if clean(p[V[0]]) != clean(p[V[1]])]
    print(f"corner fair 10 m - 1 m: mean {np.mean(d):+.1f} J, median {np.median(d):+.1f} J, "
          f"range {min(d):+.0f} to {max(d):+.0f} J; clean status changed in {len(flips)} flights {flips}")


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    q1p = perfect_q1()
    sav1 = index(q("q1", "savings"), "case", "case_kwargs", "forecast", "variant", "vs")
    headline(q1p, sav1)
    extra(q1p, sav1)
    goal_geometry(q1p)
    q1_tables(q1p, sav1)
    q2_table()
    q3_table()
    q4_table()
    q5_table()
    q6_tables()
    q7_table()
    why_tables()
    eta_forecast_table()
    corner_table()
    # Caption notes for the double-dagger cells: \ddagnote{<table>} in the report (empty if none).
    notes = ["\\expandafter\\def\\csname ddagnote-" + name + "\\endcsname{" + neg_note_file(name) + "}"
             for name in ("q6_zw", "q6_wo", "q6_tau", "q6_extra", "eta_forecast", "corner")]
    (OUT / "ddag_notes.tex").write_text("\n".join(notes) + "\n", encoding="utf-8")
    for p in sorted(OUT.glob("*.tex")):
        print(p.relative_to(ROOT_DIR))
    # Numbers quoted in the text that are in no table.
    q6 = q("q6")
    print("Q6 flights:", len(q6), "| errors:", sum(bool(r["error"]) for r in q6))
    summ = read_rows(ROOT_DIR / "reports" / "uniform_wind" / "summary.csv")
    print("summary.csv flights:", len(summ))
    e_err = [r for r in q6 if r["controller"] == ENERGY and r["seed"] is not None and r["scale"] > 0]
    print("Q6 energy error flights:", len(e_err), "failed:", sum(failed(r) for r in e_err),
          "| of them missed goal:", sum(not r["reached goal"] for r in e_err),
          "| solver failures > 0:", sum(r["solver failures"] > 0 for r in e_err))
    e1 = [r for r in q("q1") if r["controller"] == ENERGY]
    print("Q1 energy flights:", len(e1), "| largest 'progress active' fraction:",
          max(r["progress active [-]"] for r in e1))
    for wz in (0.5, 1.0):
        V = why._flown_cruise(load_log(Flight.from_row(q1p[("rising_uniform", () if wz == 0.5 else
                                                             (("wz", 1.0),), ENERGY)])))[0]
        print(f"rising {wz:g} m/s: level flight at the flown {V:.2f} m/s has air-relative gamma "
              f"{-math.degrees(math.asin(wz / V)):.1f} deg")
    r1 = {c: q1p[("rising_uniform", (("wz", 1.0),), c)]["fair energy [J]"] for c in CONTROLLERS}
    print("rising 1 m/s: energy MPC fair energy minus ZW / WO [J]:",
          f"{r1[ENERGY] - r1[ZW]:.0f} / {r1[ENERGY] - r1[WO]:.0f}")
    # Log-derived numbers quoted in the text (lambda near the goal, headwind speed dip, rising top speed).
    for case in ("headwind", "rising_uniform", "sinking_uniform"):
        lg = load_log(Flight.from_row(q1p[(case, (), ENERGY)]))
        lam = np.asarray(lg.ctrl["lambda"], float)
        print(f"{title(case)}: lambda at the end {lam[-1]:.2f} J/m, max {np.nanmax(lam):.2f} J/m")
    lg = load_log(Flight.from_row(q1p[("headwind", (), ENERGY)]))
    t, V = np.asarray(lg.t, float), lg.s[:, 2]
    m = (t > 60) & (t < why._cruise_end(lg))
    i = int(np.argmin(np.where(m, V, np.inf)))
    print(f"headwind 6 m/s: lowest airspeed in cruise after 60 s {V[i]:.2f} m/s at t = {t[i]:.1f} s; "
          f"altitude peak at t = {t[int(np.argmax(lg.s[:, 1]))]:.1f} s")
    lg = load_log(Flight.from_row(q1p[("rising_uniform", (), ENERGY)]))
    print(f"rising 0.5 m/s: top airspeed {lg.s[:, 2].max():.2f} m/s")
    for kind, scale, tau in (("scale", 2.0, 30.0), ("both", 2.0, 30.0), ("both", 1.0, 10.0)):
        g = [r for r in q6 if r["case"] == "tailwind" and r["controller"] == ENERGY and r["kind"] == kind
             and r["scale"] == scale and r["tau"] == tau and r["seed"] is not None]
        print(f"tailwind {kind} x{scale:g} tau {tau:g}: energy MPC flights {len(g)}, failed {sum(failed(r) for r in g)},"
              f" missed goal {sum(not r['reached goal'] for r in g)}, below V_min > 0.5 s "
              f"{sum(r['time below V_min [s]'] > 0.5 for r in g)}")
    print(f"Q6 cells with a dagger (mean and median of per-seed savings differ by > {OUTLIER_GAP:g} points):",
          len(DAGGERED))
    for t, v, n in DAGGERED:
        print("  ", t, v, f"({n} pairs)")
    print("Cells with negative-baseline pairs left out of the % (double dagger):")
    for t, notes in DDAGGERED.items():
        for nt in notes:
            print("  ", t, "|", nt)
    if "untagged" in DDAGGERED:
        print("WARNING: double-dagger cells in a table without a flag; give those cells a flag")
    err = [r for r in q6 if r["seed"] is not None and r["scale"] > 0 and failed(r)]
    lims = ("time below V_min [s]", "time below Z_MIN [s]", "time above Z_MAX [s]", "time |gamma| over max [s]")
    print("Q6 failed error flights, all controllers:", len(err), "| with time below V_min:",
          sum(r["time below V_min [s]"] > 0 for r in err))
    cnt = {}
    for r in err:
        if r["time below V_min [s]"] == 0:
            k = (title(r["case"], ck(r["case_kwargs"])), r["controller"],
                 tuple(x.split(" [")[0] for x in lims if r[x] > 0))
            cnt[k] = cnt.get(k, 0) + 1
    for k, v in sorted(cnt.items()):
        print("  failed without time below V_min:", k, v)


if __name__ == "__main__":
    main()
