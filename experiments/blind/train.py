"""
Train the no-forecast MPC: choose its five numbers (controller.THETA) so that the flown route is as
close as possible, in the least-squares sense, to the optimal route on the training winds.

    python -m experiments.blind.train                 # screening, then least-squares runs
    python -m experiments.blind.train --screen 48 --starts 3 --max-starts 6 --workers 18

    loss(theta) = mean over training winds of  sum of squared residuals   (run.residuals)

1. Screening: the untrained numbers plus random draws inside controller.BOUNDS, every training wind
   flown with each. This shows how much the loss can move and gives the starting points.
2. Training runs: from each of the best screened points, bounded least squares (SciPy, trust region)
   with a finite-difference Jacobian (every perturbed flight flown in parallel). More starts are
   added until the best loss stops improving (less than 1% better than before) or --max-starts.
3. Every run's final numbers are scored on the validation winds, which training never sees. The run
   with the lowest TRAINING loss is kept (validation is a check, not a selector).

Writes reports/blind/training.json (everything) and reports/blind/theta.json (the chosen numbers).
"""
import argparse
import json
import os
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from . import winds
from .controller import BOUNDS, DEFAULT, THETA

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "reports" / "blind"
LO = np.array([BOUNDS[k][0] for k in THETA])
HI = np.array([BOUNDS[k][1] for k in THETA])
FD_STEP = 0.04            # finite-difference step, as a fraction of each number's range


def to_theta(u):
    return {k: float(v) for k, v in zip(THETA, LO + np.clip(u, 0, 1) * (HI - LO))}


def to_unit(theta):
    return (np.array([theta[k] for k in THETA]) - LO) / (HI - LO)


def _task(args):
    theta, sc = args
    from . import run
    opt = winds.optimum(sc)
    log = run.fly(sc, "blind", theta)
    return run.residuals(log, opt), bool(log.reached)


class Evaluator:
    """Flies a list of parameter points over one set of winds, in one pool; remembers every result."""

    def __init__(self, pool, scenarios, history=None):
        self.pool, self.scs, self.cache = pool, scenarios, {}
        self.history = history if history is not None else []

    def many(self, us, tag=""):
        todo = [u for u in us if tuple(np.round(u, 6)) not in self.cache]
        res = self.pool.map(_task, [(to_theta(u), sc) for u in todo for sc in self.scs], chunksize=1)
        n = len(self.scs)
        for i, u in enumerate(todo):
            part = res[i * n:(i + 1) * n]
            r = np.concatenate([p[0] for p in part]) / np.sqrt(n)
            self.cache[tuple(np.round(u, 6))] = r
            self.history.append({"tag": tag, "theta": to_theta(u), "loss": float(r @ r),
                                 "reached": int(sum(p[1] for p in part)), "of": n})
        return [self.cache[tuple(np.round(u, 6))] for u in us]

    def fun(self, u, tag=""):
        return self.many([u], tag)[0]

    def jac(self, u, tag=""):
        steps = np.where(u + FD_STEP <= 1.0, FD_STEP, -FD_STEP)
        pts = [u + steps[i] * np.eye(len(u))[i] for i in range(len(u))]
        r0, rs = self.fun(u, tag), self.many(pts, tag + " fd")
        return np.stack([(r - r0) / steps[i] for i, r in enumerate(rs)], axis=1)


def main(argv=None):
    from scipy.optimize import least_squares
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--screen", type=int, default=48)
    ap.add_argument("--starts", type=int, default=3)
    ap.add_argument("--max-starts", type=int, default=6)
    ap.add_argument("--max-nfev", type=int, default=10)
    ap.add_argument("--workers", type=int, default=max(1, os.cpu_count() - 2))
    a = ap.parse_args(argv)
    say = lambda *x: print(time.strftime("%H:%M:%S"), *x, flush=True)

    train = [sc for sc in winds.train_set() if bool(winds.optimum(sc)["ok"])]
    val = [sc for sc in winds.val_set() if bool(winds.optimum(sc)["ok"])]
    say(f"{len(train)} training winds, {len(val)} validation winds, {a.workers} workers")
    OUT.mkdir(parents=True, exist_ok=True)
    out = {"theta_names": THETA, "bounds": BOUNDS, "default": DEFAULT, "fd_step": FD_STEP,
           "train": [sc["name"] for sc in train], "val": [sc["name"] for sc in val], "runs": []}

    with Pool(a.workers) as pool:
        ev, ev_val = Evaluator(pool, train), Evaluator(pool, val)
        # ---- 1. screening
        rng = np.random.default_rng(0)
        us = [to_unit(DEFAULT)] + list(rng.random((a.screen - 1, len(THETA))))
        losses = [float(r @ r) for r in ev.many(us, "screen")]
        order = np.argsort(losses)
        out["screen"] = [h for h in ev.history]
        say(f"screening: untrained loss {losses[0]:.3f}, best {losses[order[0]]:.3f}, "
            f"median {np.median(losses):.3f}")

        # ---- 2. training runs
        best, k = np.inf, 0
        while k < a.max_starts:
            u0 = us[order[k]]
            tag = f"run{k + 1}"
            sol = least_squares(lambda u: ev.fun(u, tag), np.clip(u0, 0, 1), jac=lambda u: ev.jac(u, tag),
                                bounds=(0, 1), method="trf", ftol=2e-3, xtol=5e-3, max_nfev=a.max_nfev)
            loss = float(sol.fun @ sol.fun)
            rv = ev_val.fun(sol.x, tag + " val")
            run = {"run": k + 1, "start": to_theta(u0), "start_loss": losses[order[k]],
                   "theta": to_theta(sol.x), "loss": loss, "val_loss": float(rv @ rv),
                   "nfev": int(sol.nfev), "message": sol.message,
                   "trace": [h["loss"] for h in ev.history if h["tag"] == tag]}
            out["runs"].append(run)
            say(f"{tag}: {run['start_loss']:.3f} -> {loss:.3f} (validation {run['val_loss']:.3f}) "
                + " ".join(f"{n}={v:.3g}" for n, v in run["theta"].items()))
            k += 1
            improved = loss < 0.99 * best
            best = min(best, loss)
            out["history"] = ev.history
            (OUT / "training.json").write_text(json.dumps(out, indent=1))
            if k >= a.starts and not improved:
                break

        rd = ev_val.fun(to_unit(DEFAULT), "default val")
        out["untrained"] = {"theta": DEFAULT, "loss": losses[0], "val_loss": float(rd @ rd)}
    chosen = min(out["runs"], key=lambda r: r["loss"])
    out["chosen_run"] = chosen["run"]
    out["flights"] = len(ev.history) * len(train) + len(ev_val.history) * len(val)
    (OUT / "training.json").write_text(json.dumps(out, indent=1))
    (OUT / "theta.json").write_text(json.dumps(chosen["theta"], indent=1))
    say(f"chosen run {chosen['run']}: loss {chosen['loss']:.3f} (untrained {losses[0]:.3f}); "
        f"validation {chosen['val_loss']:.3f} (untrained {out['untrained']['val_loss']:.3f}); "
        f"{out['flights']} flights")


if __name__ == "__main__":
    main()
