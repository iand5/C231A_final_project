"""Extra flights behind the report: the cost without eta, the worst test flight, and the smoothing weight.

    python -m analysis.report.flights                  # all three (about 100 flights, 10 processes)
    python -m analysis.report.flights eta worst cone   # or pick some

eta    energy MPC on 11 main cases with eta recomputed (base), fixed at 1 and fixed at 0.45
worst  the worst test flight (still air, goal 50 m below, noise seed 2): base, vertical wind ignored in
       the targets, and the same trip in a steady 0.6 m/s sink instead of the noise
cone   energy MPC with the line MPC's alpha smoothing (x1) and four times it (x4, the one used) on 14 flights

Flights go to results/report/<name>.npz and the numbers to results/report/<group>.csv.
MAX_WORKERS sets the number of processes (default 10).
"""
import csv
import os
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

OUT = Path("results/report")
WORST = "still_air|-50|2"
ETA_CASES = ("still_air", "headwind", "tailwind", "rising_air", "sinking_air", "custom_front",
             "custom_front_late", "custom_front_lift", "custom_street", "custom_wave", "mixed")
CONE_FLIGHTS = ("rising_air|-50|-", "rising_air|-50|3", "rising_air|-45|-|750", "custom_front_lift|-50|3",
                "custom_front_lift|-50|2", "thermal_x300|-50|-", "custom_street|-50|-", "custom_wave|-50|-",
                "mixed|-50|-", "mixed|+0|3", "still_air|+100|-", "still_air|-180|-|3000",
                "custom_front_lift|-50|-", "custom_front_lift|-50|1")

# group -> jobs (flight id, controller, variant). Flight ids are the ones in experiments/tuning/cases.py.
JOBS = {
    "eta": [(f"{c}|+0|-", "energy", v) for c in ETA_CASES for v in ("base", "eta1", "eta0.45")],
    "worst": [(WORST, "line", "base"), (WORST, "energy", "base"), (WORST, "energy", "no_wz"),
              ("still_air|-50|-", "line", "sink0.6"), ("still_air|-50|-", "energy", "sink0.6")],
    "cone": [(f, "energy", v) for f in CONE_FLIGHTS for v in ("ralpha1", "ralpha4")],
}


def npz_path(flight_id, controller, variant):
    return OUT / f"{flight_id.replace('|', '_')}__{controller}__{variant}.npz"


def fly(job):
    """Fly one job. Variants patch the module, so each job needs its own process (maxtasksperchild=1)."""
    flight_id, controller, variant = job
    from experiments import energy_rate as er
    from experiments import pitch_rate as pr
    from experiments.tuning import tune
    from experiments.tuning.cases import flight
    from flightlab.model import params as P
    from flightlab.model import trim_state
    from flightlab.wind.errors import ErrorTrace

    case, errors = flight(flight_id)
    R = er.R_ENERGY
    if variant.startswith("eta"):                       # fixed price of height
        value = float(variant[3:])
        er.matched_eta = lambda wx, wz: value
    elif variant == "no_wz":                            # targets computed as if there were no vertical wind
        targets, eta = er.best_v_gamma, er.matched_eta
        er.best_v_gamma = lambda wx, wz, *a: targets(wx, 0.0, *a)
        er.matched_eta = lambda wx, wz: eta(wx, 0.0)
    elif variant.startswith("sink"):                    # a steady sink, added like the noise is
        errors = ErrorTrace(np.tile([0, 0, 0, -float(variant[4:])], (2402, 1)), 0.5)
    elif variant.startswith("ralpha"):                  # multiple of the line MPC's alpha smoothing
        R = er.R_SMOOTH * np.array([1.0, float(variant[6:])])

    s0, u0 = trim_state(case.s0[2], case.s0[1], case.s0[0])
    s5, uq = pr.start(s0, u0)
    if controller == "line":
        mpc = er.PitchLineZWArrive(case.forecast, case.goal, uq,
                                   start=(float(case.s0[0]), float(case.s0[1])))
    else:
        k = tune.load_knobs("best")
        mpc = er.PitchEnergyVGFunnel(
            case.forecast, case.goal, uq, slope=k["c_f"], q_f=k["q_f"], e_tol=k["e_tol"],
            eta_window=int(k["eta_window"]), window=1, Q_e=[k["q_v"], k["q_g"]], R=R, p_scale=k["p_scale"])
    log = pr.PitchSimulator(case.forecast, errors).run(mpc, s5, case.goal, u0=uq, t_end=tune.T_END,
                                                       r_goal=P.R_G)
    x, z = log.s[:, 0], log.s[:, 1]
    cone = P.R_G / 2 + P.CONE_SLOPE * np.maximum(case.goal[0] - x, 0)
    margin = cone - np.abs(z - case.goal[1])            # height left inside the goal cone
    touches = int(np.sum((margin[1:] < 0.1) & (margin[:-1] >= 0.1)))
    np.savez(npz_path(*job), t=log.t, s=log.s, u=log.u, E_b=log.E_b, goal=case.goal, margin=margin)
    return {"flight": flight_id, "controller": controller, "variant": variant, "reached": bool(log.reached),
            "battery energy [J]": round(float(log.E_b[-1]), 1), "mean airspeed [m/s]": round(float(log.s[:, 2].mean()), 2),
            "cone edge touches": touches}


def report(group, rows):
    E = {(r["flight"], r["controller"], r["variant"]): r["battery energy [J]"] for r in rows}
    if group == "eta":
        print("extra battery compared with eta recomputed every step [%]")
        for c in ETA_CASES:
            f = f"{c}|+0|-"
            print(f"  {c:18s} " + "   ".join(
                f"{v}: {100 * (E[f, 'energy', v] / E[f, 'energy', 'base'] - 1):+5.1f}" for v in ("eta1", "eta0.45")))
    elif group == "worst":
        line, steady = E[WORST, "line", "base"], E["still_air|-50|-", "line", "sink0.6"]
        print("energy MPC battery compared with the line MPC [%]")
        print(f"  {WORST}: {100 * (E[WORST, 'energy', 'base'] / line - 1):+.1f}")
        print(f"  vertical wind ignored in the targets: {100 * (E[WORST, 'energy', 'no_wz'] / line - 1):+.1f}")
        print(f"  steady 0.6 m/s sink: {100 * (E['still_air|-50|-', 'energy', 'sink0.6'] / steady - 1):+.1f}")
    else:
        for v in ("ralpha1", "ralpha4"):
            t = {r["flight"]: r["cone edge touches"] for r in rows if r["variant"] == v}
            battery = sum(r["battery energy [J]"] for r in rows if r["variant"] == v)
            print(f"  {v}: {sum(t.values())} cone-edge touches over {len(t)} flights "
                  f"({t['rising_air|-50|-']} in rising_air|-50|-), total battery {battery / 1e3:.1f} kJ")


def main(groups):
    OUT.mkdir(parents=True, exist_ok=True)
    with Pool(int(os.environ.get("MAX_WORKERS", "10")), maxtasksperchild=1) as pool:
        for group in groups:
            rows = pool.map(fly, JOBS[group], chunksize=1)
            with open(OUT / f"{group}.csv", "w", newline="") as fh:
                w = csv.DictWriter(fh, list(rows[0]))
                w.writeheader()
                w.writerows(rows)
            print(f"\n== {group} ({len(rows)} flights, {OUT / (group + '.csv')})")
            report(group, rows)


if __name__ == "__main__":
    main(sys.argv[1:] or list(JOBS))
