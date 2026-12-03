"""
Fly one case with one or more controllers, save the logs, print the metrics, and optionally plot or
animate the flights.

    python -m experiments.run_case headwind                       # perfect forecast, both controllers
    python -m experiments.run_case headwind --seed 1              # forecast errors from seed 1
    python -m experiments.run_case 4 --seed 1 --scale 2 --kind added --plot --animate
    python -m experiments.run_case mixed --controllers energy --no-lag

Logs go to results/runs/<case>/<controller>__<errors>.npz; plots and videos to results/figures/.

From Python:
    from experiments.run_case import fly
    log = fly("headwind", "energy", seed=1)
"""
import argparse
from pathlib import Path

import numpy as np

from flightlab import Simulator
from flightlab.model import params as P, trim_state
from flightlab.mpc import CONTROLLERS, DEFAULT_CONTROLLERS
from flightlab.wind import ErrorModel, cases

RESULTS = Path("results")


def error_model(scale=1.0, kind="both", tau=30.0):
    """ErrorModel with the default sizes times `scale`. kind: both, scale (scale errors only), added."""
    d = ErrorModel()
    s_eps = np.asarray(d.sigma_eps) * scale * (kind in ("both", "scale"))
    s_e = np.asarray(d.sigma_e) * scale * (kind in ("both", "added"))
    return ErrorModel(sigma_eps=tuple(s_eps), sigma_e=tuple(s_e), tau=tau)


def errors_label(seed, scale, kind):
    return "perfect" if seed is None or scale == 0 else f"{kind}{scale:g}_seed{seed}"


def run_path(case_name, controller, seed=None, scale=1.0, kind="both", lag=True, tag="", tau=30.0):
    lab = (errors_label(seed, scale, kind) + ("" if tau == 30.0 else f"_tau{tau:g}")
           + ("" if lag else "_nolag") + (f"_{tag}" if tag else ""))
    return RESULTS / "runs" / case_name / f"{controller}__{lab}.npz"


def fly(case_name, controller, seed=None, scale=1.0, kind="both", lag=True, t_end=600.0,
        case_kwargs=None, controller_kwargs=None, save=True, tag="", tau=30.0):
    """Fly one case with one controller and return the Log (also saved unless save=False)."""
    case = cases.get(case_name, **(case_kwargs or {}))
    s0, u0 = trim_state(case.s0[2], case.s0[1], case.s0[0])
    errors = None
    if seed is not None and scale > 0:
        errors = error_model(scale, kind, tau).sample(seed, t_end=t_end + 10)
    mpc = CONTROLLERS[controller](case.forecast, case.goal, u0, **(controller_kwargs or {}))
    sim = Simulator(case.forecast, errors, lag=(P.TAU_T, P.TAU_ALPHA) if lag else None)
    log = sim.run(mpc, s0, case.goal, u0=u0, t_end=t_end)
    log.ctrl = mpc.log()
    log.meta = {"case": case.name, "description": case.description, "controller": controller,
                "seed": seed, "error_scale": scale if errors is not None else 0.0,
                "error_kind": kind, "tau": tau, "lag": lag, "goal": list(case.goal),
                "case_kwargs": case_kwargs or {}, "controller_kwargs": controller_kwargs or {}}
    if save:
        log.save(run_path(case.name, controller, seed, scale, kind, lag, tag, tau))
    return log


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("case", help="case name or SCOPE number, e.g. headwind or 2")
    ap.add_argument("--controllers", nargs="+", default=DEFAULT_CONTROLLERS,
                    choices=list(CONTROLLERS))
    ap.add_argument("--seed", type=int, default=None, help="forecast-error seed (none = perfect forecast)")
    ap.add_argument("--scale", type=float, default=1.0, help="error size, times the defaults")
    ap.add_argument("--kind", default="both", choices=["both", "scale", "added"])
    ap.add_argument("--tau", type=float, default=30.0, help="forecast-error correlation time [s]")
    ap.add_argument("--no-lag", action="store_true", help="inputs act instantly in the simulator")
    ap.add_argument("--t-end", type=float, default=600.0)
    ap.add_argument("--plot", action="store_true", help="save a plot of the flights")
    ap.add_argument("--animate", nargs="?", const="gif", choices=["gif", "mp4"],
                    help="save an animation (gif by default)")
    a = ap.parse_args(argv)

    from analysis.metrics import table
    logs = {}
    for c in a.controllers:
        print(f"flying {c} ...", flush=True)
        logs[c] = fly(a.case, c, a.seed, a.scale, a.kind, not a.no_lag, a.t_end, tau=a.tau)
    print(table(logs))

    name = cases.get(a.case).name
    stem = f"{name}__{errors_label(a.seed, a.scale, a.kind)}" + ("" if a.tau == 30.0 else f"_tau{a.tau:g}") + ("_nolag" if a.no_lag else "")
    if a.plot:
        from analysis.plots import plot_run
        out = RESULTS / "figures" / f"{stem}.png"
        plot_run(logs, cases.get(a.case), out)
        print("plot:", out)
    if a.animate:
        from analysis.animate import animate
        out = RESULTS / "figures" / f"{stem}.{a.animate}"
        animate(logs, cases.get(a.case), out)
        print("animation:", out)


if __name__ == "__main__":
    main()
