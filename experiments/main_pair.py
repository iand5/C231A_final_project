"""
The two main controllers on the core wind cases, perfect forecast: flights, metrics, charts and videos.

    WO      Baseline_wind_optimized: holds altitude, best speed for the wind measured over the last 5 s
    Energy  energy MPC with the altitude-aware price (experiments/shear/altitude_price.py), eta_ref 0.45
    EnergyF the same, but eta_ref set once at the start from the forecast along the route (--eta flight)

    python -m experiments.main_pair                         # the five cases below
    python -m experiments.main_pair headwind rising_air     # some of them
    python -m experiments.main_pair --gif --fresh
    python -m experiments.main_pair --eta ratio              # ratio cost (no rest-of-trip term), suffix _ratio
    python -m experiments.main_pair --eta flight             # eta_ref once per flight; outputs get a _etaF suffix

Cases (strongest agreed strengths): still_air, headwind (6 m/s), tailwind (8 m/s), rising_air (thermal,
3 m/s at x = 750 m), sinking_air (downdraft, 3 m/s at x = 750 m). Shear cases are named shear_<field>,
e.g. shear_head6 (headwind 6 m/s at 100 m growing with height, experiments/shear/fields.py). The trip optimum (least energy
possible, experiments/custom/optimum.py) is drawn as a gray dashed reference.

Writes, under results/main/ (not in git):
    runs/<case>/{WO,Energy,optimum}.npz     cached flights
    <case>_flight.png                       10-panel flight chart (analysis.plots.plot_run)
    <case>.mp4                              side-view video (analysis.animate)
    summary.csv                             one row per flight
and prints a table of fair energy and saving against WO.
"""
import argparse
import csv
import os
from multiprocessing import Pool
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results" / "main"
# GOAL_R=<m> in the environment: goal radius r_G in meters instead of 20 (results go to results/main_goal<m>/)
if os.environ.get("GOAL_R"):
    from flightlab.model import params as _P
    _P.R_G = float(os.environ["GOAL_R"])
    OUT = ROOT / "results" / f"main_goal{os.environ['GOAL_R']}"
# GOAL_DZ=<m>: move every goal this many meters up (+) or down (-) (results get a _dz<m> folder suffix)
GOAL_DZ = float(os.environ.get("GOAL_DZ", "0") or 0)
if GOAL_DZ:
    OUT = OUT.with_name(OUT.name + f"_dz{GOAL_DZ:+g}")
# KNOBS=<json file with a "knobs" dict, as written by experiments.tuning.tune>: fly EnergyVGf with those
# knobs, and both WXline and EnergyVGf on the instantaneous wind as in the tuning (folder suffix _<file stem>)
KNOBS = None
if os.environ.get("KNOBS"):
    import json as _json
    KNOBS = _json.loads(Path(os.environ["KNOBS"]).read_text())["knobs"]
    OUT = OUT.with_name(OUT.name + "_" + Path(os.environ["KNOBS"]).stem)
# OUT_SUFFIX=<text>: append to the results folder name (e.g. to keep runs with another setup apart)
if os.environ.get("OUT_SUFFIX"):
    OUT = OUT.with_name(OUT.name + "_" + os.environ["OUT_SUFFIX"])
# OUT_DIR=<folder>: write results there instead (the final results use OUT_DIR=results/final_cases)
if os.environ.get("OUT_DIR"):
    OUT = (ROOT / os.environ["OUT_DIR"]).resolve()
CASES = ("still_air", "headwind", "tailwind", "rising_air", "sinking_air")
LABEL = {"WO": "WO baseline", "Energy": "Energy MPC (altitude-aware price)",
         "EnergyF": "Energy MPC (eta once per flight)",
         "EnergyR": "Energy MPC (ratio cost, eta once per flight)",
         "WOq": "WO baseline (pitch-rate input)",
         "EnergyRq": "Energy MPC (ratio cost, pitch-rate input)",
         "ZWline": "Line MPC: straight line at cruise speed",
         "WOline": "Wind-optimized MPC: line at speed to fly",
         "WXline": "Line at best speed for horizontal wind",
         "EnergyVG": "Energy MPC: V and gamma from e(V, gamma)",
         "EnergyVGg": "Energy MPC: e(V, gamma), ties toward goal slope",
         "EnergyVGz": "Energy MPC: e(V, gamma) + altitude pull",
         "EnergyVGf": "Energy MPC: e(V, gamma) + soft goal funnel"}
COLORS = {"WO baseline": "#1baf7a", "Energy MPC (altitude-aware price)": "#eda100",
          "Energy MPC (eta once per flight)": "#e34948",
          "Energy MPC (ratio cost, eta once per flight)": "#4a3aa7",
          "WO baseline (pitch-rate input)": "#1baf7a",
          "Energy MPC (ratio cost, pitch-rate input)": "#4a3aa7",
          "Line MPC: straight line at cruise speed": "#2a78d6",
          "Wind-optimized MPC: line at speed to fly": "#1baf7a",
          "Line at best speed for horizontal wind": "#2a78d6",
          "Energy MPC: V and gamma from e(V, gamma)": "#e34948",
          "Energy MPC: e(V, gamma), ties toward goal slope": "#e34948",
          "Energy MPC: e(V, gamma) + altitude pull": "#e34948",
          "Energy MPC: e(V, gamma) + soft goal funnel": "#e34948"}
SUFFIX = {"Energy": "", "EnergyF": "_etaF", "EnergyR": "_ratio", "EnergyRq": "_pitch", "WOline": "_line", "EnergyVG": "_vg", "EnergyVGg": "_vgg", "EnergyVGz": "_vgz", "EnergyVGf": "_vgf"}
# --eta mode -> (baseline, energy controller)
MODES = {"fixed": ("WO", "Energy"), "flight": ("WO", "EnergyF"), "ratio": ("WO", "EnergyR"),
         "pitch": ("WOq", "EnergyRq"), "line": ("ZWline", "WOline"), "vg": ("WXline", "EnergyVG"), "vgg": ("WXline", "EnergyVGg"), "vgz": ("WXline", "EnergyVGz"), "vgf": ("WXline", "EnergyVGf"), "vgf3": ("WXline", "EnergyVGf"),
         "final": ("ZWline", "EnergyVGf")}      # the project's comparison: line MPC vs energy MPC
PITCH = ("WOq", "EnergyRq", "ZWline", "WOline", "WXline", "EnergyVG", "EnergyVGg", "EnergyVGz", "EnergyVGf")      # experiments/pitch_rate.py: pitch state, pitch-rate input, no lag
OPT_LABEL = "trip optimum (least energy possible)"
ETA_REF = 0.45


def run_path(case_name, name):
    return OUT / "runs" / case_name / f"{name}.npz"


def get_case(case_name):
    c = _base_case(case_name)
    if GOAL_DZ:
        import dataclasses
        c = dataclasses.replace(c, goal=(c.goal[0], c.goal[1] + GOAL_DZ),
                                description=c.description + f" Goal {GOAL_DZ:+g} m.")
    return c


def _base_case(case_name):
    if case_name.startswith("custom_"):
        from experiments.custom.fields import case
        return case(case_name[len("custom_"):])
    if case_name.startswith("shear_"):
        from experiments.shear.fields import case
        return case(case_name[len("shear_"):])
    from flightlab.wind import cases
    return cases.get(case_name)


def make_controller(name, forecast, goal, u0, z0=100.0):
    if name == "WO":
        from flightlab.mpc import CONTROLLERS
        return CONTROLLERS["Baseline_wind_optimized"](forecast, goal, u0)
    from experiments.shear.altitude_price import AltitudePriceEnergyMPC
    if name == "EnergyR":
        from experiments.ratio_cost import RatioEnergyMPC
        return RatioEnergyMPC(forecast, goal, u0, schedule="flight", z0=z0)
    if name == "EnergyF":
        return AltitudePriceEnergyMPC(forecast, goal, u0, schedule="flight", z0=z0)
    return AltitudePriceEnergyMPC(forecast, goal, u0, schedule="fixed", eta_ref=ETA_REF)


def fly(case_name, name, fresh=False):
    from flightlab import Simulator
    from flightlab.model import params as P, trim_state
    from flightlab.simulator import Log
    path = run_path(case_name, name)
    if path.exists() and not fresh:
        return Log.load(path)
    case = get_case(case_name)
    s0, u0 = trim_state(case.s0[2], case.s0[1], case.s0[0])
    if name in PITCH:
        from experiments import pitch_rate as pr
        from experiments import energy_rate as er
        s5, uq = pr.start(s0, u0)
        cls = {"WOq": pr.PitchWO, "EnergyRq": pr.PitchRatio,
               "ZWline": pr.PitchLineZW, "WOline": pr.PitchLineWO,
               "WXline": er.PitchLineWX, "EnergyVG": er.PitchEnergyVG, "EnergyVGg": er.PitchEnergyVGGoal, "EnergyVGz": er.PitchEnergyVGPull, "EnergyVGf": er.PitchEnergyVGFunnel}[name]
        kw = {"EnergyRq": {"schedule": "flight", "z0": float(case.s0[1])},
              "ZWline": {"start": (float(case.s0[0]), float(case.s0[1]))},
              "WOline": {"start": (float(case.s0[0]), float(case.s0[1]))},
              "WXline": {"start": (float(case.s0[0]), float(case.s0[1]))},
              "EnergyVGz": {"start": (float(case.s0[0]), float(case.s0[1]))}}.get(name, {})
        if KNOBS is not None and name == "ZWline":
            cls = er.PitchLineZWArrive                  # same arrival pull as the other two
        if KNOBS is not None and name in ("WXline", "EnergyVGf"):
            kw["window"] = 1
            if name == "EnergyVGf":
                k = KNOBS
                kw.update(slope=k["c_f"], q_f=k["q_f"], e_tol=k["e_tol"], eta_window=int(k["eta_window"]),
                          Q_e=[k["q_v"], k["q_g"]], R=er.R_ENERGY, p_scale=k["p_scale"])
        mpc = cls(case.forecast, case.goal, uq, **kw)
        log = pr.PitchSimulator(case.forecast, None).run(mpc, s5, case.goal, u0=uq, t_end=600.0, r_goal=P.R_G)
        log.ctrl = mpc.log()
        log.meta = {"case": case.name, "description": case.description, "controller": LABEL[name],
                    "seed": None, "error_scale": 0.0, "goal": list(case.goal)}
        log.save(path)
        return log
    mpc = make_controller(name, case.forecast, case.goal, u0, z0=float(case.s0[1]))
    log = Simulator(case.forecast, None, lag=(P.TAU_T, P.TAU_ALPHA)).run(mpc, s0, case.goal, u0=u0, t_end=600.0, r_goal=P.R_G)
    log.ctrl = mpc.log()
    log.meta = {"case": case.name, "description": case.description, "controller": LABEL[name],
                "seed": None, "error_scale": 0.0, "goal": list(case.goal)}
    log.save(path)
    return log


def optimum(case_name, fresh=False):
    path = run_path(case_name, "optimum")
    if path.exists() and not fresh:
        d = np.load(path)
        return {k: d[k] for k in d.files}
    from experiments.custom.optimum import trip_optimum
    case = get_case(case_name)
    o = trip_optimum(case.forecast, case.goal, float(case.s0[1]))
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, **o)
    return o


def row_of(case_name, name, log):
    from analysis.metrics import metrics
    from experiments.custom.study import breach_time
    m = metrics(log)
    z = log.s[:, 1]
    bt = breach_time(log)
    return {"case": case_name, "controller": name, **m, "z min [m]": float(z.min()),
            "z max [m]": float(z.max()), "breach time [s]": bt, "clean": bool(log.reached and bt <= 0.5)}


def optimum_row(case_name, o):
    from flightlab.model import params as P
    s = np.asarray(o["s"])
    return {"case": case_name, "controller": "optimum", "reached goal": bool(o["ok"]),
            "time [s]": float(np.asarray(o["t"])[-1]), "battery energy [J]": float(o["E_b"]),
            "fair energy [J]": float(o["E_b"]) - float(o["stored"]) / P.ETA_REF,
            "z min [m]": float(s[:, 1].min()), "z max [m]": float(s[:, 1].max()), "clean": bool(o["ok"])}


def chart(case_name, logs, opt, suffix=""):
    from analysis import plots
    from analysis.plots import MUTED, plot_run
    plots.COLORS.update(COLORS)
    fig = plot_run(logs, get_case(case_name))
    if opt is not None:
        s = np.asarray(opt["s"])
        for ax, k in ((fig.axes[0], 1), (fig.axes[1], 2)):
            ax.plot(s[:, 0], s[:, k], color=MUTED, lw=1.6, ls=(0, (5, 3)), label=OPT_LABEL)
    fig.legends[0].remove()
    h, lab = fig.axes[0].get_legend_handles_labels()
    fig.legend(h, lab, loc="upper right", ncol=len(lab), frameon=False, fontsize=9)
    fig.savefig(OUT / f"{case_name}{suffix}_flight.png", dpi=110)
    plt.close(fig)


# Extra controllers flown and drawn next to the pair (the savings column stays against the pair's baseline)
EXTRA = {"vgf3": ("ZWline",)}


def suffix_of(mode):
    return "_" + mode if (mode in EXTRA or mode == "final") else SUFFIX[MODES[mode][1]]


def one(args):
    case_name, ext, fresh, mode = args
    wo, energy = MODES[mode]
    from analysis import plots
    from analysis.animate import animate
    plots.COLORS.update(COLORS)
    names = (*EXTRA.get(mode, ()), wo, energy)
    logs = {LABEL[n]: fly(case_name, n, fresh) for n in names}
    try:
        opt = optimum(case_name, fresh)
    except Exception as err:                     # the reference is optional
        print(case_name, "trip optimum failed:", err, flush=True)
        opt = None
    rows = [row_of(case_name, n, logs[LABEL[n]]) for n in names]
    eta = logs[LABEL[energy]].ctrl.get("eta_ref")
    if eta is not None and len(eta):
        rows[-1]["eta_ref"] = float(np.asarray(eta, dtype=float)[0])
    if opt is not None:
        rows.append(optimum_row(case_name, opt))
    chart(case_name, logs, opt, suffix_of(mode))
    refs = {OPT_LABEL: np.asarray(opt["s"])} if opt is not None else None
    animate(logs, get_case(case_name), OUT / f"{case_name}{suffix_of(mode)}.{ext}", speed=8.0, fps=15, dpi=90, refs=refs)
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cases", nargs="*", default=list(CASES))
    ap.add_argument("--gif", action="store_true", help="GIF instead of MP4 (no ffmpeg needed)")
    ap.add_argument("--fresh", action="store_true", help="fly again even if cached")
    ap.add_argument("--eta", choices=tuple(MODES), default="fixed",
                    help="energy MPC eta_ref: fixed 0.45, or set once per flight from the forecast; "
                         "ratio = per-flight eta with the ratio cost (experiments/ratio_cost.py); "
                         "pitch = ratio cost and WO on the pitch-rate model (experiments/pitch_rate.py)")
    a = ap.parse_args(argv)
    OUT.mkdir(parents=True, exist_ok=True)
    wo, energy = MODES[a.eta]
    with Pool(min(len(a.cases), int(os.environ.get("MAX_WORKERS", "10")))) as pool:
        rows = [r for rs in pool.map(one, [(c, "gif" if a.gif else "mp4", a.fresh, a.eta) for c in a.cases]) for r in rs]
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(OUT / f"summary{suffix_of(a.eta)}.csv", "w", newline="") as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)
    fe = "fair energy [J]"
    print(f"\n{'case':12s} {wo + ' [J]':>10s} {energy + ' [J]':>11s} {'saving':>8s} {'optimum [J]':>12s} {'opt. saving':>12s}  clean")
    for c in a.cases:
        r = {x["controller"]: x for x in rows if x["case"] == c}
        wo_e, en = r[wo][fe], r[energy][fe]
        op = r.get("optimum", {}).get(fe, float("nan"))
        print(f"{c:12s} {wo_e:8.0f} {en:11.0f} {100 * (wo_e - en) / wo_e:+7.1f}% {op:12.0f} {100 * (wo_e - op) / wo_e:+11.1f}%"
              f"  {r[wo]['clean']}/{r[energy]['clean']}  eta_ref {r[energy].get('eta_ref', float('nan')):.3f}")
    for x in EXTRA.get(a.eta, ()):
        print(f"\n{'case':12s} {x + ' [J]':>10s}  saving vs {x}: {wo:>8s} {energy:>10s} {'optimum':>8s}")
        for c in a.cases:
            r = {y["controller"]: y for y in rows if y["case"] == c}
            b = r[x][fe]
            sv = lambda n: 100 * (b - r[n][fe]) / b if n in r else float("nan")   # noqa: E731
            print(f"{c:12s} {b:8.0f}  {'':10s} {sv(wo):+7.1f}% {sv(energy):+9.1f}% {sv('optimum'):+7.1f}%  clean {r[x]['clean']}")
    print("\nfiles in", OUT)


if __name__ == "__main__":
    main()
