"""
Tune the energy MPC (experiments.energy_rate.PitchEnergyVGFunnel) against the line baseline
(PitchLineWX) on the flights in experiments/tuning/cases.py. Goal radius 1 m throughout.

    python -m experiments.tuning.tune score                       # current knobs on the tuning set
    python -m experiments.tuning.tune score --set test             # ... on the test set
    python -m experiments.tuning.tune score --knobs best           # the best knobs found so far
    python -m experiments.tuning.tune optimize --trials 80         # Bayesian optimization (Optuna TPE)

Objective (lower is better), over the flights of a set, with s_i the fair-energy saving against the
line baseline (positive = energy MPC uses less):
    J = -mean(s_i) + LOSS_WEIGHT * mean(max(-s_i, 0)) + FAIL_WEIGHT * (fraction of flights not clean)
"clean" = reached the 1 m goal and spent at most 0.5 s outside a limit or the goal cone.

Energy is a conservative fair energy. The stored (height + speed) energy change dE between start and
finish is split into what the goal requires, dE_req = m g (z_G - z_0) + 1/2 m (V_C^2 - V_0^2) (the same
for both controllers, priced at ETA_REF = 0.45 as before), and the surplus d = dE - dE_req, credited at
ETA_GAIN = 0.50 when positive and charged at ETA_LOSS = 0.40 when negative:
    E = E_battery - dE_req / ETA_REF - d / (ETA_GAIN if d > 0 else ETA_LOSS)
The true exchange rate is near 0.45 (0.43-0.47 across the winds here), so arriving higher or faster
than needed never pays, and neither does arriving lower or slower: the tuner can't game a fixed rate.
Both controllers are also pulled softly toward level flight at V_C at the goal (energy_rate.arrival_cost);
arrival_ok is reported, not required.
A flight that never reaches the goal (crash, or passes the goal) counts as s_i = -1.

The baseline flights are flown once and cached in results/tuning/baseline_<set>.json. The study is
kept in results/tuning/study.db, so an interrupted run resumes; the best knobs go to
results/tuning/best_knobs.json and each scored run to results/tuning/score_<set>_<knobs>.csv.
"""
import argparse
import csv
import json
import os
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from flightlab.model import params as P

P.R_G = 1.0                      # 1 m goal radius (also set in every worker, which imports this module)

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "results" / "tuning"
LOSS_WEIGHT = 2.0
FAIL_WEIGHT = 1.0
ETA_GAIN, ETA_LOSS = 0.50, 0.40   # conservative exchange rates for the stored-energy correction
T_END = 1100.0                   # long enough for a 4000 m route into a 6 m/s headwind

# Current values. Window sizes are in 0.5 s samples.
# Both controllers use the wind measured at this instant (WIND_WINDOW = 1 sample, no averaging): the
# simulated measurement is exact, so averaging it would only add a delay.
WIND_WINDOW = 1
DEFAULT = {"c_f": 0.03, "q_f": 2.0, "e_tol": 0.005, "eta_window": 60,
           "q_v": 50.0, "q_g": 2000.0, "p_scale": 1.0}
# The input-smoothing weights are fixed, not tuned (R_SMOOTH for the baselines, er.R_ENERGY for the
# energy MPC): Bryson's rule r = 1/du_max^2 with du_max = 0.1 throttle per 0.5 s step and 0.4 deg of
# alpha per step (about 0.06 g of load-factor change at cruise); the energy MPC uses 0.2 deg (4x r_alpha)
# because at 0.4 deg it bounced along the goal-cone edge. The simulator can't see what chattering inputs really
# cost (motor lag, battery resistance, wear), so tuning would only ever push R down.

# Search ranges: (low, high, log scale, integer)
# (q_f, eta_window, q_v and p_scale were widened downward after the first 80-trial run piled up at
# their old lower edges: 0.2, 20, 10 and 0.3)
SPACE = {"c_f": (0.015, 0.08, True, False), "q_f": (0.02, 20.0, True, False),
         "e_tol": (0.001, 0.2, True, False), "eta_window": (6, 240, True, True),
         "q_v": (2.0, 200.0, True, False),
         "q_g": (500.0, 8000.0, True, False), "p_scale": (0.1, 3.0, True, False)}


# ------------------------------------------------------------------ one flight (runs in a worker)
def fly_one(args):
    fid, kind, knobs = args
    from analysis.metrics import metrics
    from experiments import energy_rate as er
    from experiments import pitch_rate as pr
    from experiments.custom.study import breach_time
    from experiments.tuning.cases import flight
    from flightlab.model import trim_state
    from flightlab.model.dynamics import mech_energy
    t0 = time.perf_counter()
    try:
        case, errors = flight(fid)
        s0, u0 = trim_state(case.s0[2], case.s0[1], case.s0[0])
        s5, uq = pr.start(s0, u0)
        if kind == "zero":                          # straight line at V_C, ignores the wind
            mpc = er.PitchLineZWArrive(case.forecast, case.goal, uq,
                                       start=(float(case.s0[0]), float(case.s0[1])))
        elif kind == "line":
            mpc = er.PitchLineWX(case.forecast, case.goal, uq, start=(float(case.s0[0]), float(case.s0[1])),
                                 window=WIND_WINDOW)
        else:
            k = knobs
            mpc = er.PitchEnergyVGFunnel(
                case.forecast, case.goal, uq, slope=k["c_f"], q_f=k["q_f"], e_tol=k["e_tol"],
                eta_window=int(k["eta_window"]), window=WIND_WINDOW, Q_e=[k["q_v"], k["q_g"]],
                R=er.R_ENERGY, p_scale=k["p_scale"])
        log = pr.PitchSimulator(case.forecast, errors).run(mpc, s5, case.goal, u0=uq, t_end=T_END, r_goal=P.R_G)
        m = metrics(log)
        bt = breach_time(log)
        arr = er.arrival_ok(log)
        dE = float(m["stored energy change [J]"])
        dE_req = float(mech_energy(case.goal[1], P.V_C) - mech_energy(log.s[0, 1], log.s[0, 2]))
        d = dE - dE_req
        fair = float(log.E_b[-1]) - dE_req / P.ETA_REF - d / (ETA_GAIN if d > 0 else ETA_LOSS)
        return {"flight": fid, "fair energy [J]": fair, "stored energy change [J]": dE, "surplus stored energy [J]": d,
                "battery energy [J]": float(log.E_b[-1]), "reached": bool(log.reached),
                "breach [s]": bt, "arrival ok": arr, "V end": float(log.s[-1, 2]),
                "climb end [m/s]": er.end_climb_rate(log),
                "clean": bool(log.reached and bt <= 0.5), "time [s]": float(log.t[-1]),
                "end": log.end, "wall [s]": time.perf_counter() - t0}
    except Exception as err:                      # a knob set that breaks the solver counts as a failure
        return {"flight": fid, "fair energy [J]": np.nan, "stored energy change [J]": np.nan, "surplus stored energy [J]": np.nan,
                "battery energy [J]": np.nan, "reached": False,
                "breach [s]": np.nan, "arrival ok": False, "V end": np.nan, "climb end [m/s]": np.nan,
                "clean": False, "time [s]": np.nan, "end": f"error: {err}"[:120],
                "wall [s]": time.perf_counter() - t0}


def _workers():
    return int(os.environ.get("MAX_WORKERS", "10"))   # 10 by default: leave cores for other programs


def baseline(pool, which, kind="line"):
    """Baseline results for a set, flown once and cached: kind "line" (best speed for the horizontal
    wind, the one the objective uses) or "zero" (straight line at V_C, ignoring the wind; reported only)."""
    from experiments.tuning.cases import SETS
    path = OUT / (f"baseline_{which}.json" if kind == "line" else f"baseline_{kind}_{which}.json")
    have = json.loads(path.read_text()) if path.exists() else {}
    todo = [f for f in SETS[which] if f not in have]
    if todo:
        print(f"flying {len(todo)} {kind} baseline flights ({which})", flush=True)
        for r in pool.imap_unordered(fly_one, [(f, kind, None) for f in todo]):
            have[r["flight"]] = r
        OUT.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(have, indent=1))
    return {f: have[f] for f in SETS[which]}


def evaluate(pool, which, knobs, base):
    """Fly the energy MPC on a set; returns (objective, summary, rows)."""
    from experiments.tuning.cases import SETS
    flights = SETS[which]
    rows = {r["flight"]: r for r in pool.imap_unordered(fly_one, [(f, "energy", knobs) for f in flights])}
    s, clean = [], []
    for f in flights:
        b, e = base[f]["fair energy [J]"], rows[f]["fair energy [J]"]
        sv = (b - e) / b if (np.isfinite(e) and rows[f]["reached"]) else -1.0   # a miss counts as -100%
        rows[f].update({"line fair energy [J]": b, "saving": sv, "line clean": base[f]["clean"]})
        s.append(sv)
        clean.append(rows[f]["clean"])
    s, clean = np.array(s), np.array(clean)
    J = -s.mean() + LOSS_WEIGHT * np.maximum(-s, 0).mean() + FAIL_WEIGHT * (1 - clean.mean())
    summary = {"objective": float(J), "mean saving": float(s.mean()), "median saving": float(np.median(s)),
               "worst saving": float(s.min()), "worst flight": flights[int(s.argmin())],
               "losses > 1%": int((s < -0.01).sum()), "not clean": int((~clean).sum()), "flights": len(s)}
    return float(J), summary, [rows[f] for f in flights]


def load_knobs(spec):
    if spec == "default":
        return dict(DEFAULT)
    if spec == "best":
        return {**DEFAULT, **json.loads((OUT / "best_knobs.json").read_text())["knobs"]}
    return {**DEFAULT, **json.loads(spec)}


def cmd_score(a):
    knobs = load_knobs(a.knobs)
    with Pool(_workers()) as pool:
        base = baseline(pool, a.set)
        zero = baseline(pool, a.set, "zero")
        t0 = time.perf_counter()
        J, summ, rows = evaluate(pool, a.set, knobs, base)
    sz, lz = [], []
    for r in rows:
        z = zero[r["flight"]]["fair energy [J]"]
        r["zero-wind fair energy [J]"], r["zero-wind clean"] = z, zero[r["flight"]]["clean"]
        r["saving vs zero-wind"] = (z - r["fair energy [J]"]) / z if r["reached"] else -1.0
        r["line saving vs zero-wind"] = (z - r["line fair energy [J]"]) / z
        sz.append(r["saving vs zero-wind"]), lz.append(r["line saving vs zero-wind"])
    summ.update({"mean saving vs zero-wind": float(np.mean(sz)), "median saving vs zero-wind": float(np.median(sz)),
                 "line mean saving vs zero-wind": float(np.mean(lz)),
                 "zero-wind not clean": int(sum(not zero[f]["clean"] for f in zero))})
    name = a.knobs if a.knobs in ("default", "best") else "custom"
    path = OUT / f"score_{a.set}_{name}.csv"
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"\n{'flight':26s} {'zero [J]':>9s} {'line [J]':>9s} {'energy [J]':>10s} {'saving':>8s} "
          f"{'vs zero':>8s}  clean")
    for r in rows:
        print(f"{r['flight']:26s} {r['zero-wind fair energy [J]']:9.0f} {r['line fair energy [J]']:9.0f} "
              f"{r['fair energy [J]']:10.0f} {100 * r['saving']:+7.1f}% {100 * r['saving vs zero-wind']:+7.1f}%  {r['clean']}")
    print("\nknobs:", json.dumps(knobs))
    print(json.dumps(summ, indent=1))
    print(f"{len(rows)} flights in {time.perf_counter() - t0:.0f} s; table in {path}")


def cmd_optimize(a):
    try:
        import optuna
    except ImportError:
        raise SystemExit("Optuna is not installed (pip install optuna).")
    OUT.mkdir(parents=True, exist_ok=True)
    study = optuna.create_study(study_name="energy_mpc", storage=f"sqlite:///{(OUT / 'study.db').as_posix()}",
                                load_if_exists=True, direction="minimize",
                                sampler=optuna.samplers.TPESampler(seed=0, multivariate=True))
    if not study.trials:
        study.enqueue_trial(DEFAULT)
        seed = OUT / "trial67_center.json"           # best knobs of the first 80-trial run
        if seed.exists():
            k = json.loads(seed.read_text())["knobs"]
            study.enqueue_trial({n: k[n] for n in SPACE if n in k})
    with Pool(_workers()) as pool:
        base = baseline(pool, "tuning")

        def objective(trial):
            knobs = {}
            for k, (lo, hi, log, is_int) in SPACE.items():
                knobs[k] = (trial.suggest_int(k, lo, hi, log=log) if is_int
                            else trial.suggest_float(k, lo, hi, log=log))
            t0 = time.perf_counter()
            J, summ, _ = evaluate(pool, "tuning", knobs, base)
            for key, v in summ.items():
                trial.set_user_attr(key, v)
            print(f"trial {trial.number:3d}  J {J:+.4f}  mean {100 * summ['mean saving']:+5.2f}%  "
                  f"worst {100 * summ['worst saving']:+6.1f}%  fails {summ['not clean']}  "
                  f"({time.perf_counter() - t0:.0f} s)", flush=True)
            return J

        def save_best(study, _trial):
            b = study.best_trial
            (OUT / "best_knobs.json").write_text(json.dumps(
                {"trial": b.number, "objective": b.value, "knobs": b.params, **b.user_attrs}, indent=1))

        study.optimize(objective, n_trials=a.trials, callbacks=[save_best])
    print("best:", json.dumps(study.best_trial.params), study.best_value)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("score", help="fly one knob set on a set of flights")
    s.add_argument("--set", choices=("tuning", "test"), default="tuning")
    s.add_argument("--knobs", default="default", help="default, best, or a JSON dict of knobs to change")
    o = sub.add_parser("optimize", help="Bayesian optimization with Optuna")
    o.add_argument("--trials", type=int, default=80)
    a = ap.parse_args(argv)
    {"score": cmd_score, "optimize": cmd_optimize}[a.cmd](a)


if __name__ == "__main__":
    main()
