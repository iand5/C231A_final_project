"""
Cases 4 and 5 (rising and sinking air): every flight behind docs/rising_sinking_air.md.

The wind is one smooth column of vertical wind (flightlab.wind.Bump). The study flies the three
controllers through it and answers the open questions of docs/model_and_mpc.md for this wind, plus
one question only a localized wind can ask: what if the forecast puts the column in the wrong place?

    python -m experiments.bump_study                  # all groups, cached in results/bump/runs
    python -m experiments.bump_study --groups headline horizon --workers 6
    python -m experiments.bump_study --list           # the flights, without flying them
    python -m experiments.bump_study --timing         # solve time by horizon, one flight at a time

Flights are cached one file per flight, so an interrupted run picks up where it stopped. The table of
every metric is written to results/bump/summary.csv. Figures: python -m analysis.bump_figures

Groups
    headline   both cases, three controllers, perfect forecast (and the same without actuator lag)
    shape      column strength 1 and 2 m/s, width 50 and 200 m, centre at 300 and 1200 m
    lambda     energy MPC with lambda held at the still-air value
    eta        energy MPC with eta_ref from 0.35 to 0.60
    tuned      rising air with eta_ref = 0.50: longer horizons, forecast errors, a misplaced column
    matched    every wind again with eta_ref set to the marginal efficiency of its trip optimum
    horizon    N = 10, 40, 60
    goal       goal 50 m above and below the start altitude
    errors     drifting forecast errors: scale, added, both; sizes 0.5, 1, 2; seeds 1-5
    tau        both errors at the default size, drifting faster (10 s) and slower (90 s) than 30 s
    mismatch   the forecast column is shifted, missing from the real air, or not forecast at all
    optimum    the least battery energy for the whole trip (one open-loop problem, no MPC)
"""
import argparse
import csv
import os
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

OUT = Path("results/bump")
BASELINES = ("Baseline_zero_wind_optimized", "Baseline_wind_optimized")
ALL = BASELINES + ("energy",)
ROUTE, Z0 = 1500.0, 100.0
BREACH_TOL = 0.5      # a limit broken for longer than this [s] counts as a failed flight
CONE_TOL = 1.0        # the goal cone counts as broken only beyond this [m]: both MPCs hold it as a soft
                      # limit, and a plane following its edge sits a few decimeters outside it


TAUS = (10.0, 90.0)   # correlation times flown besides the default 30 s [s]
HORIZONS = (10, 20, 40, 60)

# Median marginal efficiency of the propulsion along the trip optimum of each wind (it is nearly
# constant along the trip; printed by analysis.bump_figures). Key: (case, changed setting, value).
MATCHED_ETA = {
    ("rising", "", 0): 0.506, ("rising", "strength", 1.0): 0.461, ("rising", "strength", 2.0): 0.480,
    ("rising", "width", 50.0): 0.472, ("rising", "width", 200.0): 0.600,
    ("rising", "x_c", 300.0): 0.506, ("rising", "x_c", 1200.0): 0.506, ("rising", "dz", 50.0): 0.456,
    ("sinking", "", 0): 0.440, ("sinking", "strength", 1.0): 0.445, ("sinking", "strength", 2.0): 0.442,
    ("sinking", "width", 50.0): 0.444, ("sinking", "width", 200.0): 0.434,
    ("sinking", "x_c", 300.0): 0.440, ("sinking", "x_c", 1200.0): 0.440,
    ("sinking", "dz", 50.0): 0.421, ("sinking", "dz", -50.0): 0.465,
}


def marginal_efficiency(V, delta_t):
    """d(thrust power)/d(battery power) at fixed airspeed: what one more battery joule buys in
    mechanical energy. 0.449 at still-air cruise (eta_ref), 0.6 (= ETA_0) with the motor off."""
    from flightlab.model import params as P
    V, delta_t = np.asarray(V, float), np.asarray(delta_t, float)
    Vd = V + delta_t * (P.K_M - V)
    return 2 * P.ETA_0 * V * (2 * Vd - V) / (3 * Vd**2 - V**2)


@dataclass(frozen=True)
class Spec:
    """One flight. `case` is 'rising' or 'sinking'; strength is the size of the column [m/s]."""
    group: str
    case: str
    controller: str
    strength: float = 3.0
    x_c: float = 750.0
    width: float = 100.0
    dz: float = 0.0             # goal altitude minus start altitude [m]
    belief: str = "true"        # true | shift<m> (forecast column moved) | missing | surprise
    seed: int = -1              # -1 = no drifting errors
    scale: float = 0.0          # drifting-error size, times the defaults
    kind: str = "both"
    lag: bool = True
    ck: tuple = ()              # controller keyword arguments, as sorted (name, value) pairs
    tau: float = 30.0           # correlation time of the drifting errors [s]

    @property
    def key(self):
        parts = [self.case, f"s{self.strength:g}", f"x{self.x_c:g}", f"w{self.width:g}"]
        if self.dz:
            parts.append(f"dz{self.dz:+g}")
        if self.belief != "true":
            parts.append(self.belief)
        if self.seed >= 0:
            parts.append(f"{self.kind}{self.scale:g}_seed{self.seed}"
                         + ("" if self.tau == 30.0 else f"_tau{self.tau:g}"))
        if not self.lag:
            parts.append("nolag")
        parts += [f"{k}{v}" for k, v in self.ck]
        return "__".join([self.controller] + parts)

    @property
    def path(self):
        return OUT / "runs" / f"{self.key}.npz"

    def fields(self):
        """(true wind field, the field the controller is given)."""
        from flightlab.wind import Bump, WindField
        sign = 1.0 if self.case == "rising" else -1.0
        real = WindField(Bump(self.x_c, self.width, sign * self.strength))
        if self.belief == "true":
            return real, real
        if self.belief == "missing":          # forecast has the column, the real air does not
            return WindField(), real
        if self.belief == "surprise":         # the real air has it, the forecast does not
            return real, WindField()
        shift = float(self.belief.replace("shift", ""))
        return real, WindField(Bump(self.x_c + shift, self.width, sign * self.strength))

    @property
    def goal(self):
        return (ROUTE, Z0 + self.dz)


# ------------------------------------------------------------------ the flights of each group
def specs(groups=None):
    out = []

    def add(group, controllers=ALL, **kw):
        for case in ("rising", "sinking"):
            for c in controllers:
                out.append(Spec(group, case, c, **kw))

    add("headline")
    add("headline", lag=False)
    for tau in TAUS:
        for seed in range(1, 6):
            add("tau", seed=seed, scale=1.0, kind="both", tau=tau)
            out.append(Spec("tau", "rising", "energy", seed=seed, scale=1.0, kind="both", tau=tau,
                            ck=(("eta_ref", 0.50),)))
    for s in (1.0, 2.0):
        add("shape", strength=s)
    for w in (50.0, 200.0):
        add("shape", width=w)
    for xc in (300.0, 1200.0):
        add("shape", x_c=xc)
    add("lambda", ("energy",), ck=(("update_lambda", False),))
    for eta in (0.35, 0.40, 0.42, 0.44, 0.46, 0.48, 0.50, 0.52, 0.55, 0.60):
        add("eta", ("energy",), ck=(("eta_ref", eta),))
    for n in (10, 40, 60):
        add("horizon", ALL if n == 40 else ("energy",), ck=(("N", n),))
    for dz in (50.0, -50.0):
        add("goal", dz=dz)
    for kind in ("scale", "added", "both"):
        for scale in (0.5, 1.0, 2.0):
            for seed in range(1, 6):
                add("errors", seed=seed, scale=scale, kind=kind)
    for b in ("shift-200", "shift-100", "shift-50", "shift50", "shift100", "shift200",
              "missing", "surprise"):
        add("mismatch", belief=b)
    # rising air with eta_ref = 0.50 (the value the eta group points to): horizon and forecast errors
    for n in (40, 60):
        out.append(Spec("tuned", "rising", "energy", ck=(("N", n), ("eta_ref", 0.50))))
    for b in ("shift-100", "shift100", "missing", "surprise"):
        out.append(Spec("tuned", "rising", "energy", belief=b, ck=(("eta_ref", 0.50),)))
    for kind in ("scale", "added", "both"):
        for scale in (0.5, 1.0, 2.0):
            for seed in range(1, 6):
                out.append(Spec("tuned", "rising", "energy", seed=seed, scale=scale, kind=kind,
                                ck=(("eta_ref", 0.50),)))
    # eta_ref set to the marginal efficiency the trip optimum holds in the same wind
    for (case, name, value), eta in MATCHED_ETA.items():
        kw = {name: value} if name else {}
        out.append(Spec("matched", case, "energy", ck=(("eta_ref", eta),), **kw))
    # the trip optimum, for every wind and goal flown with a perfect forecast
    seen = set()
    for sp in list(out):
        if sp.belief == "true" and sp.seed < 0:
            k = (sp.case, sp.strength, sp.x_c, sp.width, sp.dz)
            if k not in seen:
                seen.add(k)
                out.append(Spec("optimum", sp.case, "optimum", sp.strength, sp.x_c, sp.width, sp.dz))
    out = list({s.key: s for s in reversed(out)}.values())[::-1]   # one flight per file: first group wins
    return [s for s in out if groups is None or s.group in groups]


# ------------------------------------------------------------------ one closed-loop flight
def fly(spec, save=True):
    """Fly one Spec and return the Log (saved to spec.path unless save=False)."""
    from experiments.run_case import error_model
    from flightlab import Simulator
    from flightlab.model import params as P, trim_state
    from flightlab.mpc import CONTROLLERS

    real, belief = spec.fields()
    s0, u0 = trim_state(P.V_C, Z0, 0.0)
    errors = None
    if spec.seed >= 0 and spec.scale > 0:
        errors = error_model(spec.scale, spec.kind, spec.tau).sample(spec.seed, t_end=610.0)
    mpc = CONTROLLERS[spec.controller](belief, spec.goal, u0, **dict(spec.ck))
    sim = Simulator(real, errors, lag=(P.TAU_T, P.TAU_ALPHA) if spec.lag else None)
    log = sim.run(mpc, s0, spec.goal, u0=u0, t_end=600.0)
    log.ctrl = mpc.log()
    log.meta = {"spec": {**asdict(spec), "ck": [list(p) for p in spec.ck]}, "key": spec.key}
    if save:
        log.save(spec.path)
    return log


def cone_excess(log):
    """How far outside the goal cone the plane is at each sample [m] (negative inside)."""
    from flightlab.model import params as P
    x, z = log.s[1:, 0], log.s[1:, 1]
    xG, zG = log.goal
    return np.abs(z - zG) - (P.R_G / 2 + P.CONE_SLOPE * np.maximum(xG - x, 0.0))


def breach_time(log):
    """Seconds outside any state limit: speed, altitude, flight-path angle, or the goal cone by more
    than CONE_TOL."""
    from flightlab.model import params as P
    _, z, V, gam = log.s[1:].T
    eps = 1e-6
    bad = ((V < P.V_MIN - eps) | (V > P.V_MAX + eps) | (z < P.Z_MIN - eps) | (z > P.Z_MAX + eps)
           | (np.abs(gam) > P.GAMMA_MAX + eps) | (cone_excess(log) > CONE_TOL))
    return float(bad.sum() * (log.t[1] - log.t[0]))


def row_of(spec, log):
    """Metrics of one flight, as one CSV row."""
    from analysis.metrics import metrics
    from flightlab.model import params as P
    m = metrics(log)
    z, V = log.s[:, 1], log.s[:, 2]
    row = {**asdict(spec), "ck": ";".join(f"{k}={v}" for k, v in spec.ck), "key": spec.key}
    row.update(m)
    row["z max [m]"], row["z min [m]"] = float(z.max()), float(z.min())
    row["time near V_min [s]"] = float(np.sum(V[1:] < P.V_MIN + 0.5) * (log.t[1] - log.t[0]))
    row["breach time [s]"] = breach_time(log)
    row["cone excess max [m]"] = float(max(cone_excess(log).max(), 0.0))
    row["max |gamma| time over limit [s]"] = float(np.sum(np.abs(log.s[1:, 3]) > P.GAMMA_MAX)
                                                   * (log.t[1] - log.t[0]))
    row["clean"] = bool(log.reached and row["breach time [s]"] <= BREACH_TOL)
    c = log.ctrl
    if c:
        row["iterations mean"] = float(np.mean(c["iterations"]))
        row["iterations max"] = int(np.max(c["iterations"]))
        if "gain_plan" in c:
            g = np.asarray(c["gain_plan"], float)
            row["progress limit active [solves]"] = int(np.nansum(g < P.DD_MIN + 0.5))
            lam = np.asarray(c["lambda"], float)
            row["lambda min [J/m]"], row["lambda max [J/m]"] = float(lam.min()), float(lam.max())
    return row


# ------------------------------------------------------------------ the trip optimum
def trip_optimum(spec, n=240):
    """Least battery energy from trim at the start to trim at the goal, with the whole wind known.

    One open-loop problem over the whole trip (n RK4 steps of free, equal length), with the limits of
    the MPCs and the end state of a baseline flight: 20 m before the goal point, at the goal altitude,
    in level flight at the cruise speed. Start and end states then store the same energy when the
    goal is at the start altitude, so battery energy and fair energy are the same number and no
    exchange rate enters. No actuator lag and no forecast error: this is a lower bound for the model.
    """
    import casadi as ca
    from flightlab.model import params as P, trim_state
    from flightlab.model.dynamics import battery_power, make_rhs, mech_energy
    from flightlab.mpc.common import IPOPT_OPTIONS, R_SMOOTH, V_BACKOFF, smooth_pos

    field, _ = spec.fields()
    xG, zG = spec.goal
    s0, u0 = trim_state(P.V_C, Z0, 0.0)
    rhs, z4 = make_rhs(field), ca.DM.zeros(4)
    opti = ca.Opti()
    S, U, h = opti.variable(4, n + 1), opti.variable(2, n), opti.variable()

    def step(s, u):
        k1 = rhs(s, u, z4, z4)[0]
        k2 = rhs(s + h / 2 * k1, u, z4, z4)[0]
        k3 = rhs(s + h / 2 * k2, u, z4, z4)[0]
        k4 = rhs(s + h * k3, u, z4, z4)[0]
        return s + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)

    E = 0
    opti.subject_to(S[:, 0] == s0)
    for k in range(n):
        opti.subject_to(S[:, k + 1] == step(S[:, k], U[:, k]))
        E += 0.5 * h * (battery_power(S[2, k], U[0, k]) + battery_power(S[2, k + 1], U[0, k]))
    opti.subject_to(opti.bounded(0.2, h, 1.5))
    opti.subject_to(opti.bounded(P.DT_MIN, U[0, :], P.DT_MAX))
    opti.subject_to(opti.bounded(P.ALPHA_MIN, U[1, :], P.ALPHA_MAX))
    dU = ca.horzcat(U[:, 0] - u0, U[:, 1:] - U[:, :-1])
    for i in range(2):
        opti.subject_to(opti.bounded(-P.DU_MAX[i], dU[i, :] * (P.DT / h), P.DU_MAX[i]))
    x, z, V, gam = S[0, 1:], S[1, 1:], S[2, 1:], S[3, 1:]
    cone = P.R_G / 2 + P.CONE_SLOPE * smooth_pos(xG - x)
    opti.subject_to(opti.bounded(P.V_MIN + V_BACKOFF, V, P.V_MAX))
    opti.subject_to(opti.bounded(P.Z_MIN, z, P.Z_MAX))
    opti.subject_to(opti.bounded(-P.GAMMA_MAX, gam, P.GAMMA_MAX))
    opti.subject_to(opti.bounded(-cone, z - zG, cone))
    opti.subject_to(S[:, n] == ca.vertcat(xG - P.R_G, zG, P.V_C, 0.0))
    # A light smoothing term keeps the inputs from chattering; it is not part of the energy reported.
    opti.minimize(E + 0.02 * ca.sum2(R_SMOOTH[0] * dU[0, :]**2 + R_SMOOTH[1] * dU[1, :]**2))

    T0 = (xG - P.R_G) / P.V_C
    xs = np.linspace(0.0, xG - P.R_G, n + 1)
    opti.set_initial(S, np.vstack([xs, Z0 + (zG - Z0) * xs / xs[-1], np.full(n + 1, P.V_C),
                                   np.zeros(n + 1)]))
    opti.set_initial(U, np.tile(u0[:, None], (1, n)))
    opti.set_initial(h, T0 / n)
    opti.solver("ipopt", dict(IPOPT_OPTIONS, **{"ipopt.max_iter": 800, "ipopt.max_cpu_time": 240.0, "ipopt.tol": 1e-7}))
    sol = opti.solve_limited()
    ok = bool(opti.stats().get("success"))
    Sv, Uv, hv = np.array(sol.value(S)), np.array(sol.value(U)), float(sol.value(h))
    Pb = np.array([float(battery_power(Sv[2, k], Uv[0, k])) for k in range(n)])
    Ev = float(sol.value(E))
    dE = float(mech_energy(Sv[1, -1], Sv[2, -1]) - mech_energy(Sv[1, 0], Sv[2, 0]))
    out = {"t": hv * np.arange(n + 1), "s": Sv.T, "u": Uv.T, "P_b": Pb, "E_b": Ev, "h": hv,
           "ok": ok, "stored": dE, "goal": np.array(spec.goal)}
    spec.path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(spec.path, **out)
    return out


def optimum_row(spec, o):
    from flightlab.model import params as P
    E_b, dE = float(o["E_b"]), float(o["stored"])
    s = np.asarray(o["s"])
    row = {**asdict(spec), "ck": "", "key": spec.key, "reached goal": bool(o["ok"]),
           "end": "goal" if bool(o["ok"]) else "not converged", "time [s]": float(np.asarray(o["t"])[-1]),
           "battery energy [J]": E_b, "stored energy change [J]": dE,
           "fair energy [J]": E_b - dE / P.ETA_REF,
           "final altitude error [m]": float(s[-1, 1] - spec.goal[1]),
           "min airspeed [m/s]": float(s[:, 2].min()), "z max [m]": float(s[:, 1].max()),
           "z min [m]": float(s[:, 1].min()), "breach time [s]": 0.0, "clean": bool(o["ok"])}
    return row


# ------------------------------------------------------------------ running
def _one(spec):
    """Fly (or load) one Spec and return its row. Runs in a worker process."""
    from flightlab.simulator import Log
    if spec.controller == "optimum":
        o = dict(np.load(spec.path)) if spec.path.exists() else trip_optimum(spec)
        return optimum_row(spec, o)
    log = Log.load(spec.path) if spec.path.exists() else fly(spec)
    return row_of(spec, log)


def run(groups=None, workers=None):
    todo = specs(groups)
    workers = workers or max(1, (os.cpu_count() or 2) - 2)
    print(f"{len(todo)} flights on {workers} workers", flush=True)
    rows = []
    with ProcessPoolExecutor(workers) as ex:
        futs = {ex.submit(_one, s): s for s in todo}
        for i, f in enumerate(as_completed(futs), 1):
            s = futs[f]
            try:
                r = f.result()
                rows.append(r)
                print(f"[{i}/{len(todo)}] {s.group:9s} {s.key}: {r['fair energy [J]']:.0f} J, {r['end']}",
                      flush=True)
            except Exception as err:               # keep going; report at the end
                print(f"[{i}/{len(todo)}] {s.key} FAILED: {err!r}", flush=True)
    return rows


def write_csv(rows, path=OUT / "summary.csv"):
    path.parent.mkdir(parents=True, exist_ok=True)
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, keys)
        w.writeheader()
        w.writerows(sorted(rows, key=lambda r: (r["group"], r["case"], r["key"])))
    print("wrote", path)


def time_horizons(path=OUT / "solve_times.csv"):
    """Solve time of the energy MPC for each horizon, flown one flight at a time.

    The flights in summary.csv run ten at a time, which inflates their solve times, so these are
    flown again alone (not cached) and only the solver numbers are kept. The first solve of a flight
    builds the problem and is reported apart."""
    rows = []
    for case in ("rising", "sinking"):
        for n in HORIZONS:
            spec = Spec("timing", case, "energy", ck=(("N", n),))
            c = fly(spec, save=False).ctrl
            st = 1e3 * np.asarray(c["solve_time"], float)
            rows.append({"case": case, "N": n, "window [s]": n * 0.5, "solves": len(st),
                         "first solve [ms]": st[0], "mean [ms]": st[1:].mean(),
                         "median [ms]": float(np.median(st[1:])),
                         "95th percentile [ms]": float(np.percentile(st[1:], 95)),
                         "worst [ms]": st[1:].max(),
                         "solves over the 500 ms step": int(np.sum(st[1:] > 500.0)),
                         "iterations mean": float(np.mean(c["iterations"])),
                         "iterations worst": int(np.max(c["iterations"])),
                         "failed solves": int(np.sum(~np.asarray(c["success"], bool)))})
            r = rows[-1]
            print(f"{case} N={n}: mean {r['mean [ms]']:.0f} ms, worst {r['worst [ms]']:.0f} ms", flush=True)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print("wrote", path)
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--groups", nargs="+", default=None)
    ap.add_argument("--workers", type=int, default=None)
    ap.add_argument("--list", action="store_true", help="print the flights and stop")
    ap.add_argument("--timing", action="store_true",
                    help="solve time by horizon, one flight at a time (results/bump/solve_times.csv)")
    a = ap.parse_args(argv)
    if a.timing:
        time_horizons()
        return
    if a.list:
        for s in specs(a.groups):
            print(s.group, s.key)
        print(len(specs(a.groups)), "flights")
        return
    rows = run(a.groups, a.workers)
    if a.groups is None:
        write_csv(rows)
    else:                                          # keep the rows of the groups not rerun
        path = OUT / "summary.csv"
        old = []
        if path.exists():
            with open(path, newline="") as fh:
                old = [r for r in csv.DictReader(fh) if r["group"] not in a.groups]
        write_csv(old + rows, path)


if __name__ == "__main__":
    main()
