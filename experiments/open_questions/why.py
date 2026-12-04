"""The "why" investigations for the uniform-wind report.  Each item states a hypothesis and a test that
could prove it wrong; the numbers go to results/open_questions/why/<item>.csv (+ .png) and a short
summary.md.  Reads the cached Q1 flights (run q1_lambda first) and flies a few new energy-MPC flights.

1. eta   : the altitude drift in uniform wind comes from eta_ref = 0.45 not matching the marginal
           efficiency at the level-flight throttle at the best speed.  Rerun with eta_ref set to it.
2. lambda: lambda sits below the speed-to-fly table value because the plan's own energy per meter
           (E_used - E_credit) / (d0 - dN) is below it (Yuki, still air: 4.96 vs 5.11 J/m).
3. vmin  : in the tailwind and in rising air, is the slow flight the goal-window effect, or does it
           come from the best speed sitting at or below the planning limit V_min + 0.3?
4. rising: rising air 1 m/s (picked from Q1, see summary.md): the energy MPC spends battery to climb
           that the baselines get for free.  Hypothesis: wherever eta(V, delta_t) > eta_ref, extra
           throttle turned into height earns more credit (1/eta_ref per stored J) than the battery
           it costs, so the plan raises the throttle until eta = eta_ref; that throttle is far above
           the level-flight throttle (negative in 1 m/s lift), so the plane climbs.

    python -m experiments.open_questions.why [--workers 2] [--fresh]
"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analysis.plots import _style, color, INK, MUTED
from experiments.open_questions.common import (BASELINES, CORE_CASES, ENERGY, ROOT, Flight, case_title,
                                               forecast_wind, load_log, parser, run_all, table_lambda,
                                               write_table)
from experiments.open_questions import q1_lambda
from flightlab.model import params as P
from flightlab.model.dynamics import mech_energy
from flightlab.model.speed_to_fly import best_speed
from flightlab.model.trim import eta_ref, trim
from flightlab.mpc.common import V_BACKOFF
from flightlab.mpc.energy import MIN_GAIN_FOR_UPDATE

OUT = ROOT / "why"
T_SETTLE = 20.0                 # skip the first 20 s: lambda starts at 5.11 and needs a few solves
V_PLAN_MIN = P.V_MIN + V_BACKOFF
NEAR_VMIN = 0.5                 # "near V_min": V < V_MIN + 0.5 (as in Q5)
YUKI_STILL_AIR = {"plan e/m [J/m]": 4.96, "table [J/m]": 5.11}   # Yuki's still-air report, Sec. 2.1
ETA_HIGH = 0.6                  # item 4 test: the Q2 value; not below eta(V, delta_t) for any throttle >= 0
RISING_PICK = ("rising_uniform", (("wz", 1.0),))


# ------------------------------------------------------------------ pure helpers
def level_trim(V, wx=0.0, wz=0.0):
    """(alpha, delta_t) for level flight (constant altitude) at airspeed V in steady wind (wx, wz).
    wx does not change the air-relative trim.  Vertical wind wz needs the air-relative flight-path
    angle gamma_a = -asin(wz / V), so that V sin(gamma_a) + wz = 0."""
    del wx
    return trim(V, gamma=-np.arcsin(wz / V))


def plan_energy_per_meter(ctrl):
    """Per MPC step, the plan's own energy per meter (E_used - E_credit) / (d0 - dN), as the energy
    MPC computes lambda from it (unclipped).  NaN where the plan gains less than
    MIN_GAIN_FOR_UPDATE (the controller does not update lambda there either)."""
    if not ctrl or "E_used_plan" not in ctrl:
        return np.array([])
    used = np.asarray(ctrl["E_used_plan"], float)
    credit = np.asarray(ctrl["E_credit_plan"], float)
    gain = np.asarray(ctrl["gain_plan"], float)
    out = np.full(used.shape, np.nan)
    ok = gain > MIN_GAIN_FOR_UPDATE
    out[ok] = (used[ok] - credit[ok]) / gain[ok]
    return out


def first_crossing_time(t, v, threshold, below=True, skip_first=True):
    """First time v < threshold (below=True) or v >= threshold (below=False); NaN if never.
    Row 0 (the start state) is skipped by default."""
    t, v = np.asarray(t, float), np.asarray(v, float)
    hit = v < threshold if below else v >= threshold
    if skip_first:
        hit[:1] = False
    idx = np.flatnonzero(hit)
    return float(t[idx[0]]) if idx.size else float("nan")


def window_passes_goal_time(log):
    """Time of the first MPC step whose planned final x reaches the goal x; NaN if never or if the
    plan was not logged."""
    c = log.ctrl or {}
    if "plan_S" not in c or "t" not in c:
        return float("nan")
    return first_crossing_time(c["t"], np.asarray(c["plan_S"], float)[:, -1, 0], log.goal[0],
                               below=False, skip_first=False)


# ------------------------------------------------------------------ flight helpers
def _perfect(case, ck=(), controller=ENERGY, **kw):
    """A perfect-forecast flight with the same settings as Q1's (so the cache is shared)."""
    return Flight(case=case, case_kwargs=ck, controller=controller, seed=None, kind="scale",
                  scale=1.0, **kw)


def _cruise_end(log):
    """End of the cruise phase: the moment the window passes the goal (or the end of the flight)."""
    tw = window_passes_goal_time(log)
    return float(log.t[-1]) if np.isnan(tw) else tw


def _cruise_samples(log):
    t = np.asarray(log.t, float)
    return (t >= T_SETTLE) & (t <= _cruise_end(log))


def _cruise_steps(log):
    tc = np.asarray(log.ctrl["t"], float)
    return (tc >= T_SETTLE) & (tc < _cruise_end(log))


def _drift(log):
    """Altitude change from the start to the moment the window passes the goal [m]."""
    t, z = np.asarray(log.t, float), log.s[:, 1]
    i = int(np.argmin(np.abs(t - _cruise_end(log))))
    return float(z[i] - z[0])


def _flown_cruise(log):
    """Median airspeed and actual throttle in cruise."""
    m = _cruise_samples(log)
    return float(np.median(log.s[m, 2])), float(np.median(log.u_act[m, 0]))


def _fair_per_meter_cruise(log, eta=P.ETA_REF):
    """Fair energy per meter of distance gained, over the cruise phase only."""
    t = np.asarray(log.t, float)
    i0 = int(np.argmin(np.abs(t - T_SETTLE)))
    i1 = int(np.argmin(np.abs(t - _cruise_end(log))))
    s, (xG, zG) = log.s, log.goal
    d = np.hypot(s[:, 0] - xG, s[:, 1] - zG)
    dE = mech_energy(s[i1, 1], s[i1, 2]) - mech_energy(s[i0, 1], s[i0, 2])
    return float((log.E_b[i1] - log.E_b[i0] - dE / eta) / (d[i0] - d[i1]))


def _by_path(rows, flights):
    return {f.path(): r for f, r in zip(flights, rows)}


# ------------------------------------------------------------------ 1. eta_ref
def item_eta(workers, fresh=False):
    cases = []
    for case in CORE_CASES:
        wx, wz = forecast_wind(case)
        V = float(best_speed(wx, wz))
        _, dt = level_trim(V, wx, wz)
        cases.append((case, wx, wz, V, dt, round(eta_ref(V, dt), 4)))
    before = [_perfect(c[0], variant="eta 0.45") for c in cases]
    after = [_perfect(c[0], controller_kwargs=(("eta_ref", c[5]),), variant=f"eta {c[5]}")
             for c in cases]
    base = [_perfect(c[0], controller="Baseline_wind_optimized") for c in cases]
    flights = before + after + base
    res = _by_path(run_all(flights, workers, fresh), flights)
    out = []
    for (case, wx, wz, V, dt, eta), fb, fa, fw in zip(cases, before, after, base):
        row = {"case": case, "wx [m/s]": wx, "wz [m/s]": wz, "best speed [m/s]": V,
               "level throttle at best speed [-]": dt, "eta at best speed [-]": eta}
        lb = load_log(fb)
        Vc, dtc = _flown_cruise(lb)
        row |= {"cruise airspeed (eta 0.45) [m/s]": Vc, "cruise throttle (eta 0.45) [-]": dtc,
                "eta at flown cruise point [-]": eta_ref(Vc, dtc),
                "eta of level trim at flown cruise speed [-]": eta_ref(Vc, level_trim(Vc, wx, wz)[1])}
        for tag, f in (("eta 0.45", fb), ("eta matched", fa)):
            r = res[f.path()]
            if r["error"]:
                row[f"error ({tag})"] = r["error"]
                continue
            log = load_log(f)
            row |= {f"fair energy ({tag}) [J]": r["fair energy [J]"],
                    f"battery energy ({tag}) [J]": r["battery energy [J]"],
                    f"drift before end ({tag}) [m]": _drift(log),
                    f"max |z - z_G| ({tag}) [m]": float(np.max(np.abs(log.s[:, 1] - log.goal[1]))),
                    f"final altitude error ({tag}) [m]": r["final altitude error [m]"],
                    f"clean ({tag})": bool(r["reached goal"] and r["within limits"])}
        row["fair energy (Baseline_wind_optimized) [J]"] = res[fw.path()]["fair energy [J]"]
        out.append(row)
    return out, before, after


def plot_eta(rows, before, after, path):
    fig, axes = plt.subplots(1, len(rows), figsize=(4.2 * len(rows), 3.4), squeeze=False)
    for ax, r, fb, fa in zip(axes[0], rows, before, after):
        _style(ax)
        for f, lab, c in ((fb, "eta_ref 0.45", color(ENERGY)),
                          (fa, f"eta_ref {r['eta at best speed [-]']:.4f}", INK)):
            if f.path().exists():
                log = load_log(f)
                ax.plot(log.s[:, 0], log.s[:, 1], color=c, lw=1.4, label=lab)
        ax.set_title(case_title(r["case"]), color=INK, fontsize=10)
        ax.set_xlabel("x [m]", color=MUTED)
        ax.legend(frameon=False, fontsize=8)
    axes[0][0].set_ylabel("altitude [m]", color=MUTED)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


# ------------------------------------------------------------------ 2. lambda below the table
def updating_flights():
    """Q1's perfect-forecast updating energy flights, all cases (core and extra)."""
    return [f for f in q1_lambda.flights() if f.controller == ENERGY and f.variant == "updating"
            and f.perfect]


def item_lambda():
    out = []
    for f in updating_flights():
        if not f.path().exists():
            print(f"missing {f.path()}; skipped")
            continue
        log = load_log(f)
        c = log.ctrl
        m = _cruise_steps(log)
        e = plan_energy_per_meter(c)[m]
        S = np.asarray(c["plan_S"], float)[m]
        tab = table_lambda(*forecast_wind(f.case, f.case_kwargs))
        plan = float(np.nanmedian(e))
        out.append({"case": case_title(f.case, f.case_kwargs), "source": "this run",
                    "table [J/m]": tab, "plan e/m [J/m]": plan,
                    "plan vs table [%]": 100 * (plan - tab) / tab,
                    "lambda in cruise [J/m]": float(np.median(np.asarray(c["lambda"], float)[m])),
                    "flown fair e/m in cruise [J/m]": _fair_per_meter_cruise(log),
                    "plan end z - start z [m]": float(np.median(S[:, -1, 1] - S[:, 0, 1])),
                    "plan end V - start V [m/s]": float(np.median(S[:, -1, 2] - S[:, 0, 2])),
                    "plan end gamma [deg]": float(np.rad2deg(np.median(S[:, -1, 3]))),
                    "cruise steps": int(m.sum())})
    y = YUKI_STILL_AIR
    out.append({"case": "still air", "source": "Yuki report", **y,
                "plan vs table [%]": 100 * (y["plan e/m [J/m]"] - y["table [J/m]"]) / y["table [J/m]"]})
    return out


def plot_lambda(rows, path):
    rows = [r for r in rows if r["source"] == "this run"]
    fig, ax = plt.subplots(figsize=(8.5, 3.6))
    _style(ax)
    x = np.arange(len(rows))
    ax.bar(x - 0.27, [r["table [J/m]"] for r in rows], 0.27, color=MUTED, label="table value")
    ax.bar(x, [r["plan e/m [J/m]"] for r in rows], 0.27, color=color(ENERGY), label="plan's own e/m")
    ax.bar(x + 0.27, [r["flown fair e/m in cruise [J/m]"] for r in rows], 0.27, color=INK,
           label="flown (fair) e/m")
    ax.set_xticks(x, [r["case"] for r in rows], rotation=25, fontsize=8)
    ax.set_ylabel("energy per meter [J/m]", color=MUTED)
    ax.legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


# ------------------------------------------------------------------ 3. time near V_min
def item_vmin():
    out = []
    for f in updating_flights():
        if not f.path().exists():
            continue
        log = load_log(f)
        t, V = np.asarray(log.t, float), log.s[:, 2]
        wx, wz = forecast_wind(f.case, f.case_kwargs)
        vb = float(best_speed(wx, wz))
        t_near = first_crossing_time(t, V, P.V_MIN + NEAR_VMIN)
        t_win = window_passes_goal_time(log)
        near = np.r_[False, V[1:] < P.V_MIN + NEAR_VMIN]
        dts = np.r_[0.0, np.diff(t)]
        before_w = t <= (t_win if not np.isnan(t_win) else np.inf)
        if np.isnan(t_near):
            verdict = "never near V_min"
        elif not np.isnan(t_win) and t_near >= t_win - 1.0:
            verdict = "starts at the goal window"
        else:
            verdict = "starts in cruise"
        out.append({"case": case_title(f.case, f.case_kwargs), "best speed [m/s]": vb,
                    "planning limit [m/s]": V_PLAN_MIN, "best - limit [m/s]": vb - V_PLAN_MIN,
                    "cruise airspeed [m/s]": float(np.median(V[_cruise_samples(log)])),
                    "first near V_min [s]": t_near, "window passes goal [s]": t_win,
                    "near V_min - window [s]": t_near - t_win,
                    "time near V_min before window [s]": float(np.sum(dts[near & before_w])),
                    "time near V_min after window [s]": float(np.sum(dts[near & ~before_w])),
                    "flight time [s]": float(t[-1]), "verdict": verdict})
    return out


def plot_vmin(path):
    pick = [f for f in updating_flights() if f.case in ("still_air", "tailwind", "rising_uniform")
            and not f.case_kwargs and f.path().exists()]
    fig, axes = plt.subplots(1, len(pick), figsize=(4.4 * len(pick), 3.4), squeeze=False)
    for ax, f in zip(axes[0], pick):
        _style(ax)
        log = load_log(f)
        ax.plot(log.t, log.s[:, 2], color=color(ENERGY), lw=1.3)
        ax.axhline(V_PLAN_MIN, color=MUTED, ls="--", lw=0.8, label="V_min + 0.3")
        ax.axhline(float(best_speed(*forecast_wind(f.case))), color=INK, ls=":", lw=0.9,
                   label="best speed")
        tw = window_passes_goal_time(log)
        if not np.isnan(tw):
            ax.axvline(tw, color=INK, lw=0.8, label="window passes goal")
        ax.set_title(case_title(f.case), color=INK, fontsize=10)
        ax.set_xlabel("time [s]", color=MUTED)
    axes[0][0].set_ylabel("airspeed [m/s]", color=MUTED)
    axes[0][0].legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


# ------------------------------------------------------------------ 4. rising air 1 m/s
def rising_flights():
    case, ck = RISING_PICK
    return [_perfect(case, ck, controller=b) for b in BASELINES] + [
        _perfect(case, ck, variant="eta 0.45"),
        _perfect(case, ck, controller_kwargs=(("eta_ref", ETA_HIGH),), variant=f"eta {ETA_HIGH}")]


def max_eta_at_zero_throttle():
    """Largest marginal efficiency eta(V, 0) over the airspeed range [V_MIN, V_MAX] (0.1 m/s grid);
    eta falls with throttle, so no throttle >= 0 does better."""
    return max(eta_ref(V, 0.0) for V in np.arange(P.V_MIN, P.V_MAX + 1e-9, 0.1))


def cone_top(x, goal):
    return goal[1] + P.R_G / 2 + P.CONE_SLOPE * np.maximum(goal[0] - np.asarray(x, float), 0.0)


def item_rising(workers, fresh=False):
    flights = rising_flights()
    res = _by_path(run_all(flights, workers, fresh), flights)
    out = []
    for f in flights:
        r = res[f.path()]
        row = {"flight": f.variant or f.controller, "controller": f.controller}
        if r["error"]:
            out.append(row | {"error": r["error"]})
            continue
        log = load_log(f)
        x, z, V = log.s[:, 0], log.s[:, 1], log.s[:, 2]
        th = log.u_act[:, 0]
        k = int(np.argmax(z))
        up = np.arange(len(z)) <= k
        up[0] = False
        powered = up & (th > 0.02)
        eta_m = np.array([eta_ref(V[i], th[i]) for i in np.flatnonzero(powered)])
        row |= {"battery energy [J]": r["battery energy [J]"], "fair energy [J]": r["fair energy [J]"],
                "clean": bool(r["reached goal"] and r["within limits"]),
                "peak altitude [m]": float(z[k]), "x at peak [m]": float(x[k]),
                "cone top at peak [m]": float(cone_top(x[k], log.goal)),
                "max marginal eff over V at throttle 0 [-]": max_eta_at_zero_throttle(),
                "battery to peak [J]": float(log.E_b[k]),
                "battery after peak [J]": float(log.E_b[-1] - log.E_b[k]),
                "mean throttle to peak [-]": float(np.mean(th[up])),
                "median airspeed to peak [m/s]": float(np.median(V[up])),
                "level throttle at climb airspeed [-]":
                    level_trim(float(np.median(V[up])), *forecast_wind(*RISING_PICK))[1],
                "powered share to peak [-]": float(np.mean(th[up] > 0.02)),
                "median marginal eff, powered, to peak [-]":
                    float(np.median(eta_m)) if eta_m.size else float("nan"),
                "share of climb within 1 m of cone top [-]":
                    float(np.mean(z[up] > cone_top(x[up], log.goal) - 1.0)),
                "share of descent within 1 m of cone top [-]":
                    float(np.mean(z[~up][1:] > cone_top(x[~up][1:], log.goal) - 1.0))
                    if (~up).sum() > 1 else float("nan"),
                "final altitude error [m]": r["final altitude error [m]"],
                "time [s]": r["time [s]"]}
        out.append(row)
    return out, flights


def plot_rising(flights, path):
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 3.6))
    for ax in (a1, a2):
        _style(ax)
    for i, f in enumerate(flights):
        if not f.path().exists():
            continue
        log = load_log(f)
        name = f.variant or f.controller
        c = color(f.controller) if f.controller != ENERGY else (color(ENERGY) if i == 2 else INK)
        a1.plot(log.s[:, 0], log.s[:, 1], color=c, lw=1.3, label=name)
        a2.plot(log.s[1:, 0], log.u_act[1:, 0], color=c, lw=1.0, label=name)
    xs = np.linspace(0, 1500, 50)
    a1.plot(xs, cone_top(xs, (1500.0, 100.0)), color=MUTED, ls="--", lw=0.8, label="goal cone top")
    a1.set_ylim(90, 200)
    a1.set_ylabel("altitude [m]", color=MUTED)
    a2.set_ylabel("actual throttle [-]", color=MUTED)
    for ax in (a1, a2):
        ax.set_xlabel("x [m]", color=MUTED)
    a1.legend(frameon=False, fontsize=7)
    a1.set_title("rising air 1 m/s", color=INK, fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


# ------------------------------------------------------------------ summary
def _f(v, n=2):
    return f"{v:.{n}f}"


def drift_verdict(before, after):
    """'removed' if the matched eta_ref cut the drift to at most half, else 'not removed';
    ', sign flipped' is added when the drift changed sign."""
    v = "removed" if abs(after) <= 0.5 * abs(before) else "not removed"
    return v + (", sign flipped" if before * after < 0 else "")


def _text_eta(rows):
    ok = [r for r in rows if "drift before end (eta matched) [m]" in r]
    parts, held, failed_ = [], [], []
    for r in ok:
        b, a = r["drift before end (eta 0.45) [m]"], r["drift before end (eta matched) [m]"]
        v = drift_verdict(b, a)
        s = (f"{case_title(r['case'])} (eta {_f(r['eta at best speed [-]'],4)}): drift {_f(b,1)} -> "
             f"{_f(a,1)} m, fair {_f(r['fair energy (eta 0.45) [J]'],0)} -> "
             f"{_f(r['fair energy (eta matched) [J]'],0)} J")
        (held if v == "removed" else failed_).append(s + ("" if v == "removed" else f" [{v}]"))
    flown = [r["eta at flown cruise point [-]"] for r in ok]
    parts.append("Drift removed (cut to half or less): " + ("; ".join(held) or "none") + ".")
    parts.append("Not removed: " + ("; ".join(failed_) or "none") + ".")
    parts.append(f"With eta_ref = 0.45 the flown cruise point (median airspeed and throttle) has a "
                 f"marginal efficiency of {_f(min(flown),3)}-{_f(max(flown),3)} in every case: the "
                 "plane drifts until its throttle sits where eta(V, delta_t) = eta_ref, as the "
                 "hypothesis says.")
    big = [r for r in ok if abs(r["drift before end (eta 0.45) [m]"]) >= 10.0]
    rest = [r["drift before end (eta matched) [m]"] for r in ok]
    flip = [r for r in ok if r["drift before end (eta 0.45) [m]"] * r["drift before end (eta matched) [m]"] < 0]
    parts.append(
        f"Matching eta_ref removes the large drifts (10 m or more with 0.45: "
        + ", ".join(f"{case_title(r['case'])} {_f(r['drift before end (eta 0.45) [m]'],1)} m" for r in big)
        + "). What is left in the matched runs is a residual drift of "
        + ", ".join(f"{_f(v,1)}" for v in rest)
        + " m, mostly a small climb, that eta_ref does not explain; its cause is untested here.")
    for r in flip:
        parts.append(
            f"In the {case_title(r['case'])} lowering eta_ref from 0.45 to "
            f"{_f(r['eta at best speed [-]'],4)} turned the sink into a climb, which is the direction "
            "the mechanism predicts (a lower eta_ref makes height worth more); the climb it ends with "
            "is of the same size as the residuals listed above. Matching at the flown cruise speed instead would not fix it: the "
            f"level-trim eta there is {_f(r['eta of level trim at flown cruise speed [-]'],4)}, "
            "lower still, which would make the climb larger.")
    if any(r["case"] == "still_air" for r in ok):
        r = [r for r in ok if r["case"] == "still_air"][0]
        parts.append(
            f"In still air the matched value {_f(r['eta at best speed [-]'],4)} is almost 0.45, so "
            "the rerun is not a test there; the level-trim eta at the flown speed is "
            f"{_f(r['eta of level trim at flown cruise speed [-]'],4)}, which on its own predicts a "
            "slight sink, yet the plane climbs: that climb is part of the unexplained residual.")
    return " ".join(parts)


def _text_lambda(rows):
    run = [r for r in rows if r["source"] == "this run"]
    low = [r for r in run if r["plan vs table [%]"] < 0 and r["table [J/m]"] > 1.0]
    clip = [r for r in run if r["table [J/m]"] <= 1.0]
    pv = [r["plan vs table [%]"] for r in low]
    fv = [100 * (r["flown fair e/m in cruise [J/m]"] - r["table [J/m]"]) / r["table [J/m]"] for r in low]
    gam = [r["plan end gamma [deg]"] for r in run]
    dv = [r["plan end V - start V [m/s]"] for r in run]
    t = (f"The plan's own energy per meter is below the table value in {len(low)} of "
         f"{len(run) - len(clip)} cases (where the table is above the lambda floor), by "
         f"{_f(-max(pv),1)}-{_f(-min(pv),1)} %, and lambda equals it in cruise (it is set from it). "
         f"What is actually flown, priced the same way, is {_f(min(fv),1)} to {_f(max(fv),1)} % from "
         f"the table. Every plan ends in a dive: median final flight-path angle {_f(min(gam),1)} to "
         f"{_f(max(gam),1)} deg, speed up {_f(min(dv),1)}-{_f(max(dv),1)} m/s over the window. So "
         "Yuki's still-air explanation (the free window end lets each plan borrow from a final "
         "dive the cost never pays for) carries over to every uniform wind: the plan, not the "
         "table, is optimistic.")
    for r in clip:
        t += (f" {r['case']}: the table value is {_f(r['table [J/m]'])} (the lambda floor) and the "
              f"plan's own e/m is {_f(r['plan e/m [J/m]'])} J/m, below the floor, so lambda stays "
              "clipped there.")
    return t


def _text_vmin(rows):
    cruise = [r for r in rows if r["verdict"] == "starts in cruise"]
    goal = [r for r in rows if r["verdict"] == "starts at the goal window"]
    t = ("Starts in cruise: " + "; ".join(
        f"{r['case']} (best {_f(r['best speed [m/s]'],1)} m/s, flies {_f(r['cruise airspeed [m/s]'])} "
        f"m/s, {_f(r['time near V_min before window [s]'],1)} s near V_min before the window "
        f"reaches the goal)" for r in cruise) + ". ")
    t += ("Starts at the goal window: " + "; ".join(
        f"{r['case']} ({_f(r['near V_min - window [s]'],1)} s after)" for r in goal) + ". ")
    if cruise:
        gaps = [r["best - limit [m/s]"] for r in cruise]
        t += (f"Where it starts in cruise the best speed is {_f(min(gaps),1)} to {_f(max(gaps),1)} "
              "m/s from the planning limit V_min + 0.3. Either the planner caps the speed at that "
              "limit (best speed below it) or the best speed itself is barely above it, so the "
              "cruise speed is already within 0.5 m/s of V_min: the slow flight comes from the "
              "best speed sitting at the planning limit, not from the end game. The goal-window "
              "slow-down only adds the time after the window passes the goal.")
    return t


def _text_rising(rows):
    by = {r["flight"]: r for r in rows if "error" not in r}
    e, h, w = by.get("eta 0.45"), by.get(f"eta {ETA_HIGH}"), by.get("Baseline_wind_optimized")
    if not (e and h and w):
        return "Some flights are missing; see rising.csv."
    return (
        "Picked because it is the largest surprise in Q1's perfect-forecast table: in rising air "
        f"1 m/s the energy MPC is the only controller that spends real battery on height, and it ends "
        f"{_f(e['fair energy [J]'] - w['fair energy [J]'],0)} J worse in fair energy than the "
        f"wind-optimized baseline ({_f(e['fair energy [J]'],0)} vs {_f(w['fair energy [J]'],0)} J). "
        f"It flies with throttle (mean {_f(e['mean throttle to peak [-]'],3)}, powered "
        f"{_f(100*e['powered share to peak [-]'],0)} % of the time) up to "
        f"{_f(e['peak altitude [m]'],1)} m at x = {_f(e['x at peak [m]'],0)} m, where the goal cone "
        f"top is {_f(e['cone top at peak [m]'],1)} m; all {_f(e['battery to peak [J]'],0)} J of "
        "battery are spent before the peak, and the plane then glides down to the goal riding the "
        f"cone top ({_f(100*e['share of descent within 1 m of cone top [-]'],0)} % of the descent "
        "within 1 m of it), giving the height away. Hypothesis: wherever eta(V, delta_t) > eta_ref "
        "= 0.45, extra throttle turned into height earns more credit (1/eta_ref per stored J) than "
        "the battery it costs, so the plan raises the throttle until eta = 0.45. That throttle "
        f"(mean {_f(e['mean throttle to peak [-]'],3)}) is far above the level-flight throttle at "
        f"the flown speed ({_f(e['level throttle at climb airspeed [-]'],3)} at "
        f"{_f(e['median airspeed to peak [m/s]'],2)} m/s: the lift alone more than holds altitude), "
        "so the plane climbs. Test 1, a prediction: the median marginal efficiency "
        f"of the powered climb should be 0.45; it is {_f(e['median marginal eff, powered, to peak [-]'],3)}. Test 2: "
        f"with eta_ref = {ETA_HIGH} (no lower than the largest marginal efficiency, "
        f"{_f(e['max marginal eff over V at throttle 0 [-]'],4)} at throttle 0, so no throttle "
        "setting buys height at a profit) "
        f"the throttle drops to {_f(h['mean throttle to peak [-]'],4)}, the battery to "
        f"{_f(h['battery energy [J]'],0)} J, the peak to {_f(h['peak altitude [m]'],1)} m, and the "
        f"fair energy to {_f(h['fair energy [J]'],0)} J, {_f(w['fair energy [J]'] - h['fair energy [J]'],0)} "
        "J better than the wind-optimized baseline. The climb is bounded by the goal cone, not by "
        "the cost: the cone is what makes the bought height worthless at the goal.")


def summary(eta_rows, lam_rows, vmin_rows, rise_rows):
    L = ["# Why: four investigations (uniform wind, perfect forecast)", "",
         "Every number below is from the CSV next to this file. Cruise = from t = "
         f"{T_SETTLE:g} s to the moment the window end first passes the goal x.", ""]

    L += ["## 1. eta_ref and the altitude drift (eta.csv)", "",
          "Hypothesis: the plan holds level flight only where eta_ref equals the marginal efficiency "
          "eta(V, delta_t) of the level-flight throttle; above it buying height pays in the cost "
          "(climb), below it selling height pays (sink). Test: rerun with eta_ref set to that value; "
          "the drift should mostly go. Fair energy is still priced at 0.45.", "",
          "| case | best V | level throttle | eta there | drift 0.45 -> matched [m] | "
          "max abs(z-z_G) 0.45 -> matched [m] | fair 0.45 -> matched [J] | baseline (wind) [J] |",
          "|---|---|---|---|---|---|---|---|"]
    for r in eta_rows:
        L.append(f"| {case_title(r['case'])} | {_f(r['best speed [m/s]'],1)} | "
                 f"{_f(r['level throttle at best speed [-]'],3)} | {_f(r['eta at best speed [-]'],4)} | "
                 f"{_f(r.get('drift before end (eta 0.45) [m]', np.nan),1)} -> "
                 f"{_f(r.get('drift before end (eta matched) [m]', np.nan),1)} | "
                 f"{_f(r.get('max |z - z_G| (eta 0.45) [m]', np.nan),1)} -> "
                 f"{_f(r.get('max |z - z_G| (eta matched) [m]', np.nan),1)} | "
                 f"{_f(r.get('fair energy (eta 0.45) [J]', np.nan),0)} -> "
                 f"{_f(r.get('fair energy (eta matched) [J]', np.nan),0)} | "
                 f"{_f(r['fair energy (Baseline_wind_optimized) [J]'],0)} |")
    L += ["", _text_eta(eta_rows), ""]

    L += ["## 2. lambda below the table value (lambda.csv)", "",
          "| case | table [J/m] | plan's own e/m [J/m] | plan vs table [%] | flown fair e/m [J/m] | "
          "plan end z - start z [m] | plan end V - start V [m/s] |", "|---|---|---|---|---|---|---|"]
    for r in lam_rows:
        if r["source"] != "this run":
            continue
        L.append(f"| {r['case']} | {_f(r['table [J/m]'])} | {_f(r['plan e/m [J/m]'])} | "
                 f"{_f(r['plan vs table [%]'],1)} | {_f(r['flown fair e/m in cruise [J/m]'])} | "
                 f"{_f(r['plan end z - start z [m]'])} | {_f(r['plan end V - start V [m/s]'])} |")
    y = [r for r in lam_rows if r["source"] == "Yuki report"][0]
    L += ["", f"Yuki (still air): {_f(y['plan e/m [J/m]'])} vs {_f(y['table [J/m]'])} J/m "
          f"({_f(y['plan vs table [%]'],1)} %).", "", _text_lambda(lam_rows), ""]

    L += ["## 3. Time near V_min (vmin.csv)", "",
          "| case | best V | best - (V_min+0.3) | cruise V | first near V_min [s] | window passes goal [s] | "
          "near V_min before / after window [s] | verdict |", "|---|---|---|---|---|---|---|---|"]
    for r in vmin_rows:
        L.append(f"| {r['case']} | {_f(r['best speed [m/s]'],1)} | {_f(r['best - limit [m/s]'],1)} | "
                 f"{_f(r['cruise airspeed [m/s]'])} | {_f(r['first near V_min [s]'],1)} | "
                 f"{_f(r['window passes goal [s]'],1)} | {_f(r['time near V_min before window [s]'],1)} / "
                 f"{_f(r['time near V_min after window [s]'],1)} | {r['verdict']} |")
    L += ["", "Verdict rule: 'starts at the goal window' if the speed first comes within 0.5 m/s of "
          "V_min no earlier than 1 s before the window end passes the goal x.", "", _text_vmin(vmin_rows), ""]

    L += ["## 4. Rising air 1 m/s: paying to climb (rising.csv)", "",
          "| flight | battery [J] | fair [J] | peak z [m] | x at peak [m] | battery to peak [J] | "
          "mean throttle to peak | median marginal eff., powered, to peak | climb at cone top |",
          "|---|---|---|---|---|---|---|---|---|"]
    for r in rise_rows:
        if "error" in r:
            L.append(f"| {r['flight']} | error: {r['error']} |")
            continue
        L.append(f"| {r['flight']} | {_f(r['battery energy [J]'],0)} | {_f(r['fair energy [J]'],0)} | "
                 f"{_f(r['peak altitude [m]'],1)} | {_f(r['x at peak [m]'],0)} | "
                 f"{_f(r['battery to peak [J]'],0)} | {_f(r['mean throttle to peak [-]'],3)} | "
                 f"{_f(r['median marginal eff, powered, to peak [-]'],3)} | "
                 f"{_f(100 * r['share of climb within 1 m of cone top [-]'],0)} % |")
    L += ["", _text_rising(rise_rows), ""]
    return "\n".join(L)


def main(argv=None):
    args = parser(__doc__).parse_args(argv)
    OUT.mkdir(parents=True, exist_ok=True)
    eta_rows, before, after = item_eta(args.workers, args.fresh)
    write_table(eta_rows, OUT / "eta.csv")
    plot_eta(eta_rows, before, after, OUT / "eta.png")
    lam_rows = item_lambda()
    write_table(lam_rows, OUT / "lambda.csv")
    plot_lambda(lam_rows, OUT / "lambda.png")
    vmin_rows = item_vmin()
    write_table(vmin_rows, OUT / "vmin.csv")
    plot_vmin(OUT / "vmin.png")
    rise_rows, rise = item_rising(args.workers, args.fresh)
    write_table(rise_rows, OUT / "rising.csv")
    plot_rising(rise, OUT / "rising.png")
    (OUT / "summary.md").write_text(summary(eta_rows, lam_rows, vmin_rows, rise_rows), encoding="utf-8")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
