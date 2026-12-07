"""Follow-up: the corner in the energy MPC's distance term (report Section 4.2).

Once the planning window reaches past the goal, the distance to the goal is close to |z - z_G|, a V with its
corner at the goal altitude, and IPOPT needs many more iterations (Yuki, still air).  The corner width is the
EnergyMPC option d_eps (default 1 m).  This flies d_eps = 1 m (today) and 10 m side by side.

Flights: the 9 steady-wind cases, perfect forecast and error kind "both" x1, seeds 1-5; both baselines
(cached from Q6 where they exist).  Both energy variants pass d_eps explicitly, so both fly fresh in the same
worker pool and their solve times see the same load.  Solve times are wall-clock with parallel flights;
iterations are the load-independent measure.  "Near the goal" = from the first MPC step whose plan ends past
x_G to the end of the flight.

    python -m experiments.open_questions.corner [--workers 8] [--fresh]
"""
import numpy as np

from experiments.open_questions.common import (BASELINES, CORE_CASES, ENERGY, EXTRA_CASES, ROOT, SEEDS,
                                               Flight, load_log, parser, run_all, savings_all, write_table)

OUT = ROOT / "corner"
GROUP = ("case", "case_kwargs", "kind", "scale", "tau")
EPS = {"corner 1 m": 1.0, "corner 10 m": 10.0}
SLOW_MS = 500.0                 # the MPC step: a solve longer than this would be late on the real plane


def settings():
    return [dict(seed=None, kind="scale", scale=0.0)] + [dict(seed=s, kind="both", scale=1.0) for s in SEEDS]


def flights():
    out = []
    for case, ck in [(c, ()) for c in CORE_CASES] + list(EXTRA_CASES):
        for st in settings():
            one = dict(case=case, case_kwargs=ck, **st)
            out += [Flight(controller=b, **one) for b in BASELINES]
            out += [Flight(controller=ENERGY, controller_kwargs=(("d_eps", eps),), variant=v, **one)
                    for v, eps in EPS.items()]
    return out


def near_goal_stats(log):
    """Solver statistics from the first step whose plan ends past the goal to the end of the flight."""
    c = log.ctrl
    it = np.asarray(c["iterations"], float)
    ms = np.asarray(c["solve_time"], float) * 1000
    ok = np.asarray(c["success"], bool)
    past = np.asarray(c["plan_S"])[:, -1, 0] >= log.goal[0]
    k0 = int(np.argmax(past)) if past.any() else len(it)
    post = slice(k0, len(it))
    nan = float("nan")
    return {"window passes goal [s]": float(np.asarray(c["t"])[k0]) if k0 < len(it) else nan,
            "median iterations before [-]": float(np.median(it[:k0])) if k0 else nan,
            "median iterations near goal [-]": float(np.median(it[post])) if k0 < len(it) else nan,
            "median solve near goal [ms]": float(np.median(ms[post])) if k0 < len(it) else nan,
            "worst solve near goal [ms]": float(np.max(ms[post])) if k0 < len(it) else nan,
            f"solves near goal > {SLOW_MS:g} ms": int(np.sum(ms[post] > SLOW_MS)),
            "solver failures": int(np.sum(~ok))}


def main(argv=None):
    args = parser(__doc__).parse_args(argv)
    fl = flights()
    rows = run_all(fl, args.workers, args.fresh)
    for f, r in zip(fl, rows):
        if f.controller == ENERGY and not r["error"]:
            r.update(near_goal_stats(load_log(f)))
    write_table(rows, OUT / "table.csv")
    sav = savings_all(rows, GROUP)
    write_table(sav, OUT / "savings.csv")
    e = [r for r in rows if r["controller"] == ENERGY and not r["error"]]
    for v in EPS:
        rs = [r for r in e if r["variant"] == v]
        print(f"{v}: median iterations near goal {np.nanmedian([r['median iterations near goal [-]'] for r in rs]):.0f}, "
              f"worst near-goal solve {np.nanmax([r['worst solve near goal [ms]'] for r in rs]):.0f} ms, "
              f"> {SLOW_MS:g} ms: {sum(r[f'solves near goal > {SLOW_MS:g} ms'] for r in rs)}, "
              f"solver failures {sum(r['solver failures'] for r in rs)}, "
              f"clean {sum(bool(r['reached goal'] and r['within limits']) for r in rs)} of {len(rs)}")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
