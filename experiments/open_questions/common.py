"""Shared helpers for the open-question scripts (q1 ... q6): a hashable `Flight` description, a
cached/parallel runner, and the clean-pair savings summary.  Runs go to results/open_questions/."""
import argparse
import csv
import os
import tempfile
import re
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from flightlab.model import params as P

ROOT = Path("results/open_questions")
BASELINES = ("Baseline_zero_wind_optimized", "Baseline_wind_optimized")
ENERGY = "energy"
CONTROLLERS = BASELINES + (ENERGY,)
CORE_CASES = ("still_air", "headwind", "tailwind", "rising_uniform", "sinking_uniform")
EXTRA_CASES = (("headwind_light", ()), ("tailwind_light", ()),
               ("rising_uniform", (("wz", 1.0),)), ("sinking_uniform", (("wz", 1.0),)))
SEEDS = (1, 2, 3, 4, 5)
QUICK_T_END = 40.0


def forecast_wind(case, case_kwargs=()):
    """(wx, wz) of the case's forecast at the start point, as plain floats."""
    from flightlab.wind import cases
    c = cases.get(case, **dict(case_kwargs))
    w, _ = c.forecast(float(c.s0[0]), float(c.s0[1]))
    return float(w[0]), float(w[1])


def table_lambda(wx, wz):
    """Speed-to-fly table energy per metre at (wx, wz), clipped into the controller's lambda range."""
    from flightlab.model.speed_to_fly import best_energy_per_meter
    from flightlab.mpc.energy import LAMBDA_RANGE
    return float(np.clip(best_energy_per_meter(wx, wz), *LAMBDA_RANGE))


def case_title(case, case_kwargs=()):
    """Short display name for tables and figures, e.g. 'headwind 6 m/s', 'rising 1 m/s'."""
    wx, wz = forecast_wind(case, case_kwargs)
    if case == "still_air" or (wx == 0 and wz == 0):
        return "still air"
    if wz:
        return f"{'rising' if wz > 0 else 'sinking'} {abs(wz):g} m/s"
    return f"{'headwind' if wx < 0 else 'tailwind'} {abs(wx):g} m/s"


def case_set(quick=False, extras=False):
    """(case, case_kwargs) pairs a script flies: the core cases, plus the extra cases if asked.
    --quick flies headwind only."""
    if quick:
        return [("headwind", ())]
    return [(c, ()) for c in CORE_CASES] + (list(EXTRA_CASES) if extras else [])


class Kwargs(dict):
    """A dict that can be a group key (hashable); prints and writes to CSV like a plain dict."""
    __hash__ = lambda self: hash(tuple(sorted(self.items())))


def _fmt(v):
    return re.sub(r"[^A-Za-z0-9._=-]", "", f"{v:g}" if isinstance(v, float) else str(v))


@dataclass(frozen=True)
class Flight:
    case: str
    controller: str
    seed: int | None = None
    scale: float = 1.0
    kind: str = "both"
    tau: float = 30.0
    lag: bool = True
    t_end: float = 600.0
    case_kwargs: tuple = ()          # sorted (key, value) pairs
    controller_kwargs: tuple = ()
    variant: str = ""                # plot/table label only; not part of the flight

    @property
    def perfect(self):
        return self.seed is None or self.scale == 0

    def label(self):
        if self.perfect:
            err = "perfect"
        else:
            err = f"seed{self.seed}_{self.kind}{_fmt(float(self.scale))}_tau{_fmt(float(self.tau))}"
        parts = [self.controller, err, "lag" if self.lag else "nolag", f"t{_fmt(float(self.t_end))}"]
        parts += [f"c-{k}={_fmt(v)}" for k, v in self.case_kwargs]
        parts += [f"k-{k}={_fmt(v)}" for k, v in self.controller_kwargs]
        return "_".join(parts)

    def path(self):
        return ROOT / "runs" / self.case / f"{self.label()}.npz"

    def settings(self):
        return {"case": self.case, "controller": self.controller, "seed": self.seed,
                "scale": self.scale, "kind": self.kind, "tau": self.tau, "lag": self.lag,
                "t_end": self.t_end, "case_kwargs": Kwargs(self.case_kwargs),
                "controller_kwargs": Kwargs(self.controller_kwargs), "variant": self.variant}

    @classmethod
    def from_row(cls, row):
        """Rebuild the Flight from an in-memory row (as made by settings() / run_all): the inverse
        of settings().  Kwargs may be dicts or (key, value) pairs; missing optional keys get the
        defaults.  Values must already be Python types (not CSV strings)."""
        kw = lambda v: tuple(sorted((v or {}).items() if isinstance(v, dict) else v or ()))
        d = cls.__dataclass_fields__
        get = lambda k: row.get(k, d[k].default)
        return cls(case=row["case"], controller=row["controller"], seed=get("seed"),
                   scale=get("scale"), kind=get("kind"), tau=get("tau"), lag=get("lag"),
                   t_end=get("t_end"), case_kwargs=kw(row.get("case_kwargs")),
                   controller_kwargs=kw(row.get("controller_kwargs")),
                   variant=row.get("variant") or "")


def load_log(f):
    from flightlab.simulator import Log
    return Log.load(f.path())


def progress_active_fraction(log, dd_min=P.DD_MIN, tol=0.5):
    """Fraction of MPC steps (far enough from the goal) where the planned progress gain sits at its
    lower bound dd_min.  NaN if the controller recorded no gain_plan."""
    c = log.ctrl or {}
    if "gain_plan" not in c or "plan_S" not in c:
        return float("nan")
    gain = np.asarray(c["gain_plan"], float)
    pos = np.asarray(c["plan_S"])[:, 0, :2]
    d0 = np.hypot(log.goal[0] - pos[:, 0], log.goal[1] - pos[:, 1])
    far = d0 > dd_min + P.R_G / 2
    if not far.any():
        return float("nan")
    return float(np.mean(gain[far] <= dd_min + tol))


def _save_atomic(log, path):
    """Write to a temp .npz in the same folder, then replace: no half-written cache files."""
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(suffix=".npz", prefix=path.stem + ".", dir=path.parent)
    os.close(fd)
    try:
        log.save(tmp)
        os.replace(tmp, path)
    except BaseException:
        if os.path.exists(tmp):
            os.remove(tmp)
        raise


def group_by_path(flights):
    """{cache path: first flight with that path} and {cache path: [input indices]}."""
    first, idx = {}, {}
    for i, f in enumerate(flights):
        first.setdefault(f.path(), f)
        idx.setdefault(f.path(), []).append(i)
    return first, idx


def fan_out(flights, idx, result_by_path):
    """One row per requested flight, in input order, each with its own settings (incl. variant)."""
    rows = [None] * len(flights)
    for path, ids in idx.items():
        res = result_by_path[path]
        for i in ids:
            rows[i] = flights[i].settings() | {k: v for k, v in res.items()
                                               if k not in flights[i].settings()}
    return rows


def fly_one(f, fresh=False):
    from analysis.metrics import metrics
    from experiments.run_case import fly
    if f.path().exists() and not fresh:
        log = load_log(f)
    else:
        log = fly(f.case, f.controller, seed=f.seed, scale=f.scale, kind=f.kind, lag=f.lag,
                  t_end=f.t_end, case_kwargs=dict(f.case_kwargs),
                  controller_kwargs=dict(f.controller_kwargs), save=False, tau=f.tau)
        _save_atomic(log, f.path())
    m = metrics(log)
    return f.settings() | m | {"lambda mean [J/m]": m.get("lambda mean [J/m]", float("nan")),
                               "progress active [-]": progress_active_fraction(log), "error": ""}


def _worker(job):
    f, fresh = job
    try:
        return fly_one(f, fresh)
    except Exception as err:
        return f.settings() | {"error": f"{type(err).__name__}: {err}"}


def run_all(flights, workers=8, fresh=False):
    """Fly each distinct cache path once and fan the result out to every requested flight."""
    flights = list(flights)
    first, idx = group_by_path(flights)
    jobs = list(first.items())
    print(f"{len(jobs)} flights on {workers} workers", flush=True)
    res = {}
    with ProcessPoolExecutor(workers) as ex:
        futs = {ex.submit(_worker, (f, fresh)): path for path, f in jobs}
        for n, fut in enumerate(as_completed(futs), 1):
            path = futs[fut]
            f = first[path]
            try:
                r = fut.result()
            except Exception as err:               # worker process died
                r = f.settings() | {"error": f"{type(err).__name__}: {err}"}
            res[path] = r
            tail = f"ERROR {r['error']}" if r["error"] else                 f"{r['fair energy [J]']:.0f} J, {r['end']}"
            print(f"[{n}/{len(jobs)}] {f.case} {f.label()}: {tail}", flush=True)
    rows = fan_out(flights, idx, res)
    print(f"{sum(bool(r['error']) for r in rows)} errors", flush=True)
    return rows


def failed(row):
    return bool(row.get("error") or not row["reached goal"] or not row["within limits"])


def clean_savings(rows, group_by, baseline):
    """Energy-vs-baseline saving per (group, variant), over seeds where both flights are clean.

    Counting rule: every energy row is counted. It adds to "energy failures" if it failed, and to
    "baseline failures" if its same-group, same-seed baseline failed or is missing. Savings use
    only pairs where both are clean ("pairs clean").  A clean pair whose baseline fair energy is <= 0 is
    left out of the percentage (dividing by it would flip or blow up the sign) and counted in
    "pairs negative baseline"; "mean extra energy [J]" = mean(energy - baseline fair energy) over all
    clean pairs, so the energy comparison is always available.  "savings per seed" holds only the pairs
    that enter the percentage.  Two baselines with the same (group, seed) raise ValueError."""
    key = lambda r: (tuple(r[g] for g in group_by), r["variant"])
    base = {}
    for r in rows:
        if r["controller"] == baseline:
            k = (key(r)[0], r["seed"])
            if k in base:
                raise ValueError(f"duplicate baseline for group {k[0]}, seed {k[1]}: "
                                 "group_by is too coarse")
            base[k] = r
    cells = {}
    for r in rows:
        if r["controller"] == ENERGY:
            cells.setdefault(key(r), []).append(r)
    out = []
    for (grp, variant), ens in cells.items():
        per_seed, extra, nb, ne, nneg = {}, [], 0, 0, 0
        for e in ens:
            b = base.get((grp, e["seed"]))
            bf, ef = (b is None or failed(b)), failed(e)
            nb += bf
            ne += ef
            if not bf and not ef:
                eb, ee = b["fair energy [J]"], e["fair energy [J]"]
                extra.append(ee - eb)
                if eb > 0:
                    per_seed[e["seed"]] = 100 * (eb - ee) / eb
                else:
                    nneg += 1
        vals = list(per_seed.values())
        out.append(dict(zip(group_by, grp)) | {
            "variant": variant, "vs": baseline, "pairs clean": len(extra),
            "mean saving [%]": float(np.mean(vals)) if vals else float("nan"),
            "savings per seed": per_seed, "baseline failures": nb, "energy failures": ne,
            "pairs negative baseline": nneg,
            "mean extra energy [J]": float(np.mean(extra)) if extra else float("nan")})
    return out


def savings_all(rows, group_by):
    """clean_savings against each baseline, concatenated."""
    return [s for b in BASELINES for s in clean_savings(rows, group_by, b)]


def write_table(rows, path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, keys)
        w.writeheader()
        w.writerows(rows)


def parser(description):
    ap = argparse.ArgumentParser(description=description)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--fresh", action="store_true", help="ignore cached flights")
    ap.add_argument("--quick", action="store_true",
                    help=f"smoke run: headwind, seed 1, t_end={QUICK_T_END:g} s")
    return ap
