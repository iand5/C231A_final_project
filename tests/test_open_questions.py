import pytest
import numpy as np


def test_error_model_tau_passed_through():
    from experiments.run_case import error_model
    assert error_model(1.0, "both", tau=10.0).tau == 10.0


def test_run_path_tau_label():
    from experiments.run_case import run_path
    assert "tau" not in run_path("headwind", "energy", 1, 1.0, "both").name
    assert "_tau120" in run_path("headwind", "energy", 1, 1.0, "both", tau=120.0).name


def test_fly_records_tau():
    from experiments.run_case import fly
    log = fly("headwind", "Baseline_wind_optimized", seed=1, tau=10.0, t_end=2.0, save=False)
    assert log.meta["tau"] == 10.0


# ---- Task 2: limit-breach metrics ----
import numpy as np
from analysis.metrics import limit_breaches, metrics
from flightlab.simulator import Log


def _log(z=None, V=None, gam=None, dt=0.02, n=500):
    """Legal level flight by default; only the arrays a test overrides break a limit."""
    t = np.arange(n) * dt
    z = np.full(n, 100.0) if z is None else z
    V = np.full(n, 12.35) if V is None else V
    gam = np.zeros(n) if gam is None else gam
    s = np.column_stack([12.35 * t, z, V, gam])
    return Log(t=t, s=s, u=np.zeros((n, 2)), u_act=np.zeros((n, 2)), w=np.zeros((n, 2)),
               q=np.zeros((n, 4)), P_b=np.zeros(n), E_b=np.zeros(n),
               goal=(1500, 100), end="goal")


def test_short_dip_is_within_limits():
    z = np.full(500, 100.0); z[100:120] = 19.0           # 0.4 s below Z_MIN
    b = limit_breaches(_log(z=z))
    assert b["time below Z_MIN [s]"] == pytest.approx(0.4, abs=0.021)
    assert b["within limits"] is True


def test_long_dip_breaks_limits():
    z = np.full(500, 100.0); z[100:130] = 19.0           # 0.6 s
    assert limit_breaches(_log(z=z))["within limits"] is False


def test_steep_climb_breaks_limits():
    g = np.zeros(500); g[200:260] = np.deg2rad(31)      # 1.2 s
    b = limit_breaches(_log(gam=g))
    assert b["longest limit breach [s]"] == pytest.approx(1.2, abs=0.021)
    assert b["within limits"] is False


def test_metrics_contains_breach_keys():
    m = metrics(_log())
    assert m["within limits"] is True and "time above Z_MAX [s]" in m


# ---- Task 3: goal override for the uniform cases ----
def test_goal_dz():
    from flightlab.wind import cases
    assert cases.get("headwind").goal == (1500.0, 100.0)
    assert cases.get("headwind", goal_dz=-30.0).goal == (1500.0, 70.0)
    assert cases.get(3, goal_dz=30.0).goal == (1500.0, 130.0)
    assert cases.get("headwind", goal_dz=-30.0).description.endswith("goal -30 m.")
    assert "goal" not in cases.get("headwind").description


# ---- Task 4: shared helper ----
import re
from dataclasses import replace
from experiments.open_questions.common import (Flight, clean_savings, progress_active_fraction,
                                               run_all)


WO = "Baseline_wind_optimized"
ZW = "Baseline_zero_wind_optimized"


def _row(controller, seed, fair, reached=True, within=True):
    return {"case": "headwind", "variant": "", "error": "", "controller": controller, "seed": seed,
            "fair energy [J]": fair, "reached goal": reached, "within limits": within}


def test_label_unique_per_setting():
    base = Flight("headwind", "energy", seed=1)
    variants = [replace(base, tau=10.0), replace(base, t_end=40.0), replace(base, scale=2.0),
                replace(base, kind="scale"), replace(base, lag=False),
                replace(base, case_kwargs=(("goal_dz", 30.0),)),
                replace(base, controller_kwargs=(("eta_ref", 0.35),))]
    labels = {f.label() for f in [base, *variants]}
    assert len(labels) == 1 + len(variants)


def test_label_ignores_variant():
    base = Flight("headwind", "energy", seed=1)
    assert replace(base, variant="x").label() == base.label()


def test_label_is_safe_filename():
    f = Flight("tailwind", "energy", seed=2, case_kwargs=(("goal_dz", -30.0),),
               controller_kwargs=(("eta_ref", 0.35), ("update_lambda", False)))
    assert re.fullmatch(r"[A-Za-z0-9._=-]+", f.label())


def test_perfect_label():
    assert "perfect" in Flight("headwind", WO).label()
    assert Flight("headwind", WO, seed=3, scale=0.0).label() == Flight("headwind", WO).label()


def test_clean_savings_counts_failures():
    rows = [_row(WO, 1, 1000), _row("energy", 1, 900),
            _row(WO, 2, 1000), _row("energy", 2, 800, reached=False),
            _row(WO, 3, 1000, within=False), _row("energy", 3, 950)]
    (s,) = clean_savings(rows, ("case",), WO)
    assert s["pairs clean"] == 1 and s["vs"] == WO and s["mean saving [%]"] == pytest.approx(10.0)
    assert s["energy failures"] == 1 and s["baseline failures"] == 1


def test_progress_active_fraction_missing_keys():
    log = _log(); log.ctrl = {"t": np.arange(3.0)}
    assert np.isnan(progress_active_fraction(log))


def test_run_all_survives_worker_error():
    rows = run_all([Flight("no_such_case", "energy")], workers=1)
    assert rows[0]["error"]


# ---- Task 4 fix round 1 ----
def test_run_all_same_path_flies_once_keeps_variants():
    a = Flight("no_such_case", "energy", variant="A")
    b = Flight("no_such_case", "energy", variant="B")
    rows = run_all([a, b], workers=1)
    assert [r["variant"] for r in rows] == ["A", "B"]
    assert all(r["error"] for r in rows)


def test_group_by_path_and_fan_out():
    from experiments.open_questions.common import fan_out, group_by_path
    fl = [Flight("headwind", WO, seed=1), Flight("headwind", WO, seed=2),
          Flight("headwind", "energy", seed=1, variant="x"),
          Flight("headwind", "energy", seed=1, variant="y")]
    first, idx = group_by_path(fl)
    assert len(first) == 3 and sorted(map(len, idx.values())) == [1, 1, 2]
    rows = fan_out(fl, idx, {p: {"v": i} for i, p in enumerate(first)})
    assert [r["variant"] for r in rows] == ["", "", "x", "y"]
    assert rows[2]["v"] == rows[3]["v"] and rows[0]["v"] != rows[1]["v"]


def test_save_atomic_leaves_no_temp(tmp_path):
    from experiments.open_questions.common import _save_atomic
    p = tmp_path / "sub" / "x.npz"
    _save_atomic(_log(n=10), p)
    assert [q.name for q in p.parent.iterdir()] == ["x.npz"]
    assert Log.load(p).end == "goal"


def test_clean_savings_duplicate_baseline_raises():
    rows = [_row(WO, 1, 1000), _row(WO, 1, 990), _row("energy", 1, 900)]
    with pytest.raises(ValueError, match="seed 1"):
        clean_savings(rows, ("case",), WO)


def test_clean_savings_negative_baseline_left_out_of_percent():
    rows = [_row(WO, 1, 1000), _row("energy", 1, 900),
            _row(WO, 2, -200), _row("energy", 2, 300),
            _row(WO, 3, 0), _row("energy", 3, 100)]
    (s,) = clean_savings(rows, ("case",), WO)
    assert s["pairs clean"] == 3 and s["pairs negative baseline"] == 2
    assert s["mean saving [%]"] == pytest.approx(10.0)       # only seed 1; no sign flip
    assert list(s["savings per seed"]) == [1]
    assert s["mean extra energy [J]"] == pytest.approx((-100 + 500 + 100) / 3)


def test_clean_savings_all_negative_baseline():
    (s,) = clean_savings([_row(WO, 1, -50), _row("energy", 1, 950)], ("case",), WO)
    assert s["pairs clean"] == 1 and s["pairs negative baseline"] == 1
    assert np.isnan(s["mean saving [%]"]) and s["mean extra energy [J]"] == pytest.approx(1000)


def test_clean_savings_energy_without_baseline():
    (s,) = clean_savings([_row("energy", 1, 900)], ("case",), WO)
    assert s["pairs clean"] == 0 and s["baseline failures"] == 1 and s["energy failures"] == 0


# ---- Task 5: Q1 flight lists ----
from experiments.open_questions.common import BASELINES, CONTROLLERS, CORE_CASES, ENERGY, EXTRA_CASES


def test_q1_flights():
    from experiments.open_questions import q1_lambda as q1
    fl = q1.flights()
    core = [f for f in fl if not f.case_kwargs and f.case in CORE_CASES]
    assert len(core) == 1 * 5 + 4 * 6 * 5                # still air: perfect only
    assert len(fl) == len(core) + 4 * 3                  # extras: perfect, all three controllers
    assert not any(f.case == "still_air" and f.seed is not None for f in fl)
    assert {f.variant for f in fl if f.controller == ENERGY} == {"updating", "fixed 5.11", "fixed forecast"}
    assert {f.controller for f in fl} == set(CONTROLLERS)
    assert all(f.kind == "scale" for f in fl if f.seed is not None)
    extra = [f for f in fl if f not in core]
    assert all(f.perfect and f.variant in ("", "updating") for f in extra)
    assert {(f.case, f.case_kwargs) for f in extra} == set(EXTRA_CASES)
    assert len(q1.flights(quick=True)) == 5 * 2          # headwind: perfect + seed 1


def test_q1_fixed_lambdas():
    from experiments.open_questions import q1_lambda as q1
    fl = q1.flights()
    f = next(f for f in fl if f.case == "headwind" and f.variant == "fixed forecast")
    assert dict(f.controller_kwargs)["lam0"] == pytest.approx(9.2, abs=0.1)
    f = next(f for f in fl if f.variant == "fixed 5.11")
    assert dict(f.controller_kwargs) == {"lam0": 5.11, "update_lambda": False}
    f = next(f for f in fl if f.case == "rising_uniform" and f.variant == "fixed forecast")
    assert dict(f.controller_kwargs)["lam0"] == pytest.approx(1.0, abs=1.0)   # clipped table value


def test_q1_forecast_label_and_separate_groups():
    from experiments.open_questions import q1_lambda as q1
    from experiments.open_questions.common import clean_savings
    assert q1.forecast_label({"seed": None, "scale": 1.0}) == "perfect"
    assert q1.forecast_label({"seed": 1, "scale": 0}) == "perfect"
    assert q1.forecast_label({"seed": 1, "scale": 1.0}) == "scale error"

    def row(ctrl, seed, e, variant=""):
        r = {"case": "headwind", "controller": ctrl, "seed": seed, "scale": 1.0, "variant": variant,
             "error": "", "reached goal": True, "within limits": True, "fair energy [J]": e}
        r["forecast"] = q1.forecast_label(r)
        return r
    rows = [row(WO, None, 100.0), row("energy", None, 90.0, "updating"),
            row(WO, 1, 100.0), row("energy", 1, 80.0, "updating")]
    sav = {s["forecast"]: s["mean saving [%]"] for s in clean_savings(rows, ("case", "forecast"), WO)}
    assert sav == {"perfect": pytest.approx(10.0), "scale error": pytest.approx(20.0)}


def test_q1_oracle_flights(monkeypatch):
    from types import SimpleNamespace
    from experiments.open_questions import q1_lambda as q1
    from experiments.open_questions.common import table_lambda
    monkeypatch.setattr(q1, "load_log", lambda f: SimpleNamespace(
        w=np.array([[-6.0, 0.0], [-4.0, 0.0]])))
    en = lambda case, seed, **kw: {"case": case, "controller": ENERGY, "variant": "updating",
                                   "seed": seed, "scale": 1.0, "kind": "scale", "tau": 30.0,
                                   "lag": True, "t_end": 600.0, "error": "", **kw}
    rows = [en("headwind", None), en("headwind", 2), en("still_air", None), en("tailwind", 3),
            en("headwind", 4, variant="fixed 5.11"), en("headwind", 5, error="boom"),
            {**en("headwind", 1), "controller": WO}]
    out = q1.oracle_flights(rows)
    assert [(f.case, f.seed) for f in out] == [("headwind", 2), ("tailwind", 3)]
    assert all(f.variant == "oracle" and f.controller == ENERGY for f in out)
    kw = dict(out[0].controller_kwargs)
    assert kw["update_lambda"] is False
    assert kw["lam0"] == pytest.approx(table_lambda(-5.0, 0.0), abs=1e-3)


# ---- Task 6: Q2 / Q3 flight lists ----
def test_q2_flights():
    from experiments.open_questions import q2_eta_ref as q2
    fl = q2.flights()
    assert len(fl) == 25 and all(f.perfect for f in fl)
    assert {f.case for f in fl} == set(CORE_CASES) and not any(f.case_kwargs for f in fl)
    assert {f.controller for f in fl if not f.variant} == set(BASELINES)
    etas = {dict(f.controller_kwargs)["eta_ref"] for f in fl if f.controller == ENERGY}
    assert etas == {0.35, 0.45, 0.6}
    assert len(q2.flights(quick=True)) == 5


def test_q3_flights():
    from experiments.open_questions import q3_window as q3
    fl = q3.flights()
    assert len(fl) == 45 and all(f.perfect for f in fl)
    assert {f.controller for f in fl} == set(CONTROLLERS)
    for case in {f.case for f in fl}:
        for c in CONTROLLERS:
            assert {dict(f.controller_kwargs)["N"] for f in fl
                    if f.case == case and f.controller == c} == {10, 20, 40}
    assert len(q3.flights(quick=True)) == 6


# ---- Task 7: Q4 / Q7 ----
def test_q4_flights():
    from experiments.open_questions import q4_goal as q4
    fl = q4.flights()
    assert len(fl) == 120
    assert {f.case for f in fl} == set(CORE_CASES)
    assert {dict(f.case_kwargs)["goal_dz"] for f in fl} == {30.0, -30.0}
    assert all(f.kind == "both" and f.scale == 1.0 for f in fl if not f.perfect)
    assert {f.seed for f in fl} == {None, 1, 2, 3}
    assert q4.forecast_label(fl[0].settings()) == "perfect"
    assert q4.forecast_label(fl[3].settings()) == "error"


def test_q4_quick_exact_set():
    from experiments.open_questions import q4_goal as q4
    from experiments.open_questions.common import QUICK_T_END
    fl = q4.flights(quick=True)
    assert {(f.case, f.t_end, f.lag, f.kind, f.scale) for f in fl} == \
        {("headwind", QUICK_T_END, True, "both", 1.0)}
    assert {(dict(f.case_kwargs)["goal_dz"], f.seed, f.controller) for f in fl} == \
        {(dz, s, c) for dz in (30.0, -30.0) for s in (None, 1) for c in CONTROLLERS}
    assert len(fl) == 12


def test_q4_savings_never_pool_perfect_and_error():
    from experiments.open_questions import q4_goal as q4
    from experiments.open_questions.common import clean_savings
    rows = []
    for seed in (None, 1):
        for c, e in (("baseline", 100.0), ("energy", 90.0)):
            rows.append(_row(c, seed, e) | {"case": "headwind", "variant": "", "goal_dz": 30.0,
                                            "scale": 1.0})
    for r in rows:
        r["forecast"] = q4.forecast_label(r)
    sav = clean_savings(rows, ("case", "goal_dz", "forecast"), WO)
    assert {s["forecast"] for s in sav} == {"perfect", "error"}


def test_q7_flights():
    from experiments.open_questions import q7_stability as q7
    fl = q7.flights()
    assert len(fl) == 30 and all(f.perfect for f in fl)
    assert {f.case for f in fl} == set(CORE_CASES) and {f.controller for f in fl} == set(CONTROLLERS)
    assert {f.lag for f in fl} == {True, False}


def test_q7_quick_exact_set():
    from experiments.open_questions import q7_stability as q7
    from experiments.open_questions.common import QUICK_T_END
    fl = q7.flights(quick=True)
    assert {(f.case, f.t_end, f.lag, f.controller) for f in fl} == \
        {("headwind", QUICK_T_END, lag, c) for lag in (True, False) for c in CONTROLLERS}
    assert len(fl) == 6


def test_q7_second_half_stats_constant_is_zero():
    from experiments.open_questions import q7_stability as q7
    st = q7.second_half_stats(_log())
    assert st["std V, 2nd half [m/s]"] == pytest.approx(0.0, abs=1e-9)
    assert st["std z, 2nd half [m]"] == pytest.approx(0.0, abs=1e-9)
    assert st["V oscillations, 2nd half"] == 0


def test_q7_second_half_stats_uses_second_half_and_counts_oscillations():
    from experiments.open_questions import q7_stability as q7
    n = 1000
    t = np.arange(n) * 0.02
    V = np.full(n, 12.0)
    h = t >= t[-1] / 2
    V[h] += 0.5 * np.sign(np.sin(2 * np.pi * (t[h] - t[h][0]) / 2.0 + 0.1))   # 1 crossing per s
    z = np.where(h, 100.0, 100.0 + 50 * np.sin(t))       # first half varies; second constant
    st = q7.second_half_stats(_log(z=z, V=V, n=n))
    assert st["std z, 2nd half [m]"] == pytest.approx(0.0)
    assert st["std V, 2nd half [m/s]"] == pytest.approx(0.5, abs=0.02)
    assert 8 <= st["V oscillations, 2nd half"] <= 11
    # tiny wiggle below the hysteresis band is not an oscillation
    V2 = 12.0 + 0.01 * np.sign(np.sin(40 * t))
    assert q7.second_half_stats(_log(V=V2, n=n))["V oscillations, 2nd half"] == 0


# ---- Task 8: Q6 ----
def test_q6_flights():
    from experiments.open_questions import q6_forecast_error as q6
    fl = q6.flights()
    assert len({(f.case, f.label(), f.case_kwargs) for f in fl}) == len(fl)
    assert {f.controller for f in fl} == set(CONTROLLERS)
    for case in CORE_CASES:
        mine = [f for f in fl if f.case == case and not f.case_kwargs]
        assert len(mine) == (168 if case != "still_air" else 78)
    assert not [f for f in fl if f.case == "still_air" and f.kind == "scale" and f.scale > 0]
    extra = [f for f in fl if f.case_kwargs or f.case.endswith("_light")]
    assert len(extra) == 4 * 3 * 6
    assert {(f.case, f.case_kwargs) for f in extra} == set(EXTRA_CASES)
    assert all(f.perfect or (f.kind == "both" and f.scale == 1.0 and f.tau == 30.0) for f in extra)
    perfect = [f for f in fl if f.perfect]
    assert len(perfect) == (5 + 4) * 3
    assert all(f.scale == 0.0 and f.seed is None for f in perfect)
    assert {f.tau for f in fl if not f.perfect} == {10.0, 30.0, 120.0}
    assert all(f.kind == "both" and f.scale == 1.0 for f in fl if f.tau != 30.0)


def test_q6_quick_exact_set():
    from experiments.open_questions import q6_forecast_error as q6
    from experiments.open_questions.common import QUICK_T_END
    fl = q6.flights(quick=True)
    got = {(f.case, f.t_end, f.lag, f.seed, f.kind, f.scale, f.tau, f.controller) for f in fl}
    want = set()
    for c in CONTROLLERS:
        want.add(("headwind", QUICK_T_END, True, None, "scale", 0.0, 30.0, c))
        want.add(("headwind", QUICK_T_END, True, 1, "scale", 1.0, 30.0, c))
        for tau in (30.0, 120.0):
            want.add(("headwind", QUICK_T_END, True, 1, "both", 1.0, tau, c))
    assert got == want and len(fl) == 12


def test_q6_failures_by_tolerance():
    from experiments.open_questions import q6_forecast_error as q6
    def r(ctrl, breach, reached=True, error="", seed=1, scale=1.0):
        return {"case": "headwind", "case_kwargs": {}, "controller": ctrl, "error": error,
                "reached goal": reached, "longest limit breach [s]": breach, "seed": seed, "scale": scale}
    rows = [r(ZW, 0.0), r(ZW, 0.7), r(ZW, 1.5), r(ZW, 0.0, reached=False),
            r(ZW, float("nan"), error="boom"), r("energy", 0.0), r("energy", 2.5),
            r("energy", 3.0, seed=None), r("energy", 3.0, scale=0.0)]      # perfect: not counted
    res = q6.failures_by_tolerance(rows)
    out = {(x["controller"], x["tolerance [s]"]): x["failures"] for x in res}
    assert out[(ZW, 0.5)] == 4 and out[(ZW, 1.0)] == 3 and out[(ZW, 2.0)] == 2
    assert out[("energy", 0.5)] == 1 and out[("energy", 2.0)] == 1
    assert {x["flights"] for x in res if x["controller"] == "energy"} == {2}


def test_q6_savings_never_pool_perfect_and_error():
    from experiments.open_questions.common import clean_savings
    rows = []
    for seed, scale in ((None, 0.0), (1, 1.0)):
        for c, e in (("baseline", 100.0), ("energy", 90.0)):
            rows.append(_row(c, seed, e) | {"case": "headwind", "variant": "", "kind": "scale",
                                            "scale": scale, "tau": 30.0})
    sav = clean_savings(rows, ("case", "kind", "scale", "tau"), WO)
    assert {s["scale"] for s in sav} == {0.0, 1.0}


# ---- Task 9: Q5 cost vs metric ----
def _q5_log(n=11, V=None, plan_x=None, with_plan=True):
    t = np.arange(n) * 0.5
    s = np.column_stack([10.0 * t, np.full(n, 100.0), np.full(n, 12.0) if V is None else V,
                         np.zeros(n)])
    ctrl = {}
    if with_plan:
        ctrl = {"t": t[:-1].copy(),
                "plan_S": np.zeros((n - 1, 4, 4))}
        ctrl["plan_S"][:, -1, 0] = np.linspace(0, 40, n - 1) if plan_x is None else plan_x
    return Log(t=t, s=s, u=np.zeros((n, 2)), u_act=np.zeros((n, 2)), w=np.zeros((n, 2)),
               q=np.zeros((n, 4)), P_b=np.zeros(n), E_b=np.arange(n) * 10.0,
               goal=(25.0, 100.0), end="goal", ctrl=ctrl)


def test_time_near_vmin():
    from experiments.open_questions.q5_cost_metric import time_near_vmin
    V = np.full(11, 12.0)
    V[3:5] = 10.9          # 2 samples of 0.5 s -> 1.0 s
    V[0] = 10.0            # row 0 is skipped
    assert time_near_vmin(_q5_log(V=V)) == pytest.approx(1.0)
    assert time_near_vmin(_q5_log()) == 0.0


def test_energy_after_plan_passes_goal():
    from experiments.open_questions.q5_cost_metric import energy_after_plan_passes_goal
    log = _q5_log(plan_x=np.array([0, 5, 10, 20, 30, 30, 30, 30, 30, 30.0]))
    # first plan end >= 25 is step 4 -> t = 2.0 -> index 4 -> E_b[-1] - E_b[4]
    assert energy_after_plan_passes_goal(log) == pytest.approx(100.0 - 40.0)
    assert energy_after_plan_passes_goal(_q5_log(plan_x=np.zeros(10))) == 0.0
    assert np.isnan(energy_after_plan_passes_goal(_q5_log(with_plan=False)))


# ---- final review: one shared row -> Flight rebuild ----
@pytest.mark.parametrize("f", [
    Flight("tailwind", "energy", seed=2, scale=2.0, kind="added", tau=120.0, lag=False, t_end=40.0,
           case_kwargs=(("goal_dz", -30.0),),
           controller_kwargs=(("eta_ref", 0.35), ("update_lambda", False)), variant="eta 0.35"),
    Flight("headwind", WO, seed=None, tau=10.0, case_kwargs=(("goal_dz", 30.0),),
           variant="perfect"),
    Flight("still_air", "energy", controller_kwargs=(("N", 40),), variant="N 40"),
])
def test_flight_from_row_round_trip(f):
    row = f.settings() | {"variant": f.variant, "fair energy [J]": 1.0, "error": ""}
    g = Flight.from_row(row)
    assert g == f and g.path() == f.path()


# ---- Task 1 (uniform-wind report): vertical cases, three controllers ----
def test_vertical_cases():
    from flightlab.wind import cases
    w, _ = cases.get("rising_uniform").forecast(0, 100)
    assert w[0] == 0 and w[1] == pytest.approx(0.5)
    w, _ = cases.get("sinking_uniform", wz=1.0).forecast(0, 100)
    assert w[1] == pytest.approx(-1.0)
    assert cases.get("rising_uniform", goal_dz=-30).goal[1] == 70
    assert "rising_uniform" in cases.CASES and "sinking_uniform" in cases.CASES


def test_forecast_wind():
    from experiments.open_questions.common import forecast_wind
    assert forecast_wind("headwind") == (-6.0, 0.0)
    assert forecast_wind("rising_uniform", (("wz", 1.0),)) == (0.0, 1.0)
    assert forecast_wind("still_air") == (0.0, 0.0)


def test_table_lambda_clipped():
    from experiments.open_questions.common import table_lambda
    assert table_lambda(0, 1.0) == 1.0
    assert abs(table_lambda(-6, 0) - 9.2) < 0.1


def test_case_kwargs_change_path():
    from experiments.open_questions.common import ENERGY
    assert Flight("rising_uniform", ENERGY).path() !=         Flight("rising_uniform", ENERGY, case_kwargs=(("wz", 1.0),)).path()


def test_scale_error_acts_on_vertical_wind():
    from experiments.run_case import fly
    log = fly("rising_uniform", WO, seed=1, kind="scale", scale=1, t_end=5, save=False)
    assert np.max(np.abs(np.asarray(log.w)[:, 1] - 0.5)) > 1e-3


def _three(seed, zw, wo, en, skip_zw=False):
    rows = [_row(WO, seed, wo), _row("energy", seed, en)]
    if not skip_zw:
        rows.append(_row(ZW, seed, zw))
    return rows


def test_savings_vs_each_baseline():
    from experiments.open_questions.common import savings_all
    rows = _three(1, 1000, 800, 720) + _three(2, 1000, 800, 600)
    out = {r["vs"]: r for r in savings_all(rows, ("case",))}
    assert len(out) == 2
    assert out[ZW]["mean saving [%]"] == pytest.approx((28 + 40) / 2)
    assert out[WO]["mean saving [%]"] == pytest.approx((10 + 25) / 2)


def test_savings_missing_one_baseline():
    from experiments.open_questions.common import savings_all
    rows = _three(1, 1000, 800, 720) + _three(2, 1000, 800, 600, skip_zw=True)
    out = {r["vs"]: r for r in savings_all(rows, ("case",))}
    assert out[ZW]["baseline failures"] == 1 and out[ZW]["pairs clean"] == 1
    assert out[WO]["baseline failures"] == 0 and out[WO]["pairs clean"] == 2


def test_savings_error_row_counts_as_failure():
    from experiments.open_questions.common import savings_all
    rows = _three(1, 1000, 800, 720)
    rows.append({"case": "headwind", "variant": "", "controller": "energy", "seed": 2,
                 "error": "RuntimeError: x"})
    out = {r["vs"]: r for r in savings_all(rows, ("case",))}
    assert out[WO]["energy failures"] == 1


# ---- Task 4 (uniform-wind report): the "why" investigations, pure helpers ----
def test_level_trim_still_air_matches_trim():
    from experiments.open_questions.why import level_trim
    from flightlab.model.trim import trim
    a, dt = trim(12.35)
    assert level_trim(12.35) == pytest.approx((a, dt), abs=1e-9)


def test_level_trim_horizontal_wind_changes_nothing():
    from experiments.open_questions.why import level_trim
    assert level_trim(14.8, wx=-6.0) == pytest.approx(level_trim(14.8), abs=1e-9)


@pytest.mark.parametrize("wz", [0.5, -0.5])
def test_level_trim_vertical_wind_holds_altitude(wz):
    from experiments.open_questions.why import level_trim
    from flightlab.model.dynamics import f_np
    V = 12.0
    a, dt = level_trim(V, wz=wz)
    gam = -np.arcsin(wz / V)
    sdot = f_np([0.0, 100.0, V, gam], [dt, a], w=(0.0, wz))
    assert sdot[1] == pytest.approx(0.0, abs=1e-9)          # altitude held
    assert sdot[2:] == pytest.approx([0.0, 0.0], abs=1e-9)  # steady
    # rising air needs less throttle than still air, sinking air more
    assert (dt < level_trim(V)[1]) == (wz > 0)


def test_plan_energy_per_meter():
    from experiments.open_questions.why import plan_energy_per_meter
    ctrl = {"E_used_plan": np.array([600.0, 650.0, 100.0]),
            "E_credit_plan": np.array([20.0, -50.0, 0.0]),
            "gain_plan": np.array([116.0, 140.0, 2.0])}
    e = plan_energy_per_meter(ctrl)
    assert e[:2] == pytest.approx([5.0, 5.0])
    assert np.isnan(e[2])                                 # too little gain: no lambda update either
    assert plan_energy_per_meter({}).size == 0


def test_first_crossing_time():
    from experiments.open_questions.why import first_crossing_time
    t = np.arange(6) * 0.5
    v = np.array([10.0, 12.0, 11.5, 10.9, 10.8, 12.0])
    assert first_crossing_time(t, v, 11.1) == pytest.approx(1.5)          # row 0 skipped
    assert first_crossing_time(t, v, 11.1, skip_first=False) == 0.0
    assert first_crossing_time(t, v, 11.9, below=False) == pytest.approx(0.5)
    assert np.isnan(first_crossing_time(t, v, 5.0))


def test_window_passes_goal_time():
    from experiments.open_questions.why import window_passes_goal_time
    log = _q5_log(plan_x=np.array([0, 5, 10, 20, 30, 30, 30, 30, 30, 30.0]))
    assert window_passes_goal_time(log) == pytest.approx(2.0)
    assert np.isnan(window_passes_goal_time(_q5_log(plan_x=np.zeros(10))))
    assert np.isnan(window_passes_goal_time(_q5_log(with_plan=False)))


# ---- Task 5: report figures (table-to-figure helpers on a tiny synthetic table) ----
def _fig_row(ctrl, seed, scale, breach, case="headwind", kind="both", reached=True, variant="", **kw):
    return {"case": case, "case_kwargs": {}, "controller": ctrl, "seed": seed, "scale": scale, "kind": kind,
            "tau": 30.0, "lag": True, "t_end": 600.0, "controller_kwargs": {}, "variant": variant,
            "reached goal": reached, "within limits": breach <= 0.5, "longest limit breach [s]": breach,
            "fair energy [J]": 100.0 if ctrl != "energy" else 90.0, "error": ""} | kw


def test_report_figure_helpers(tmp_path, monkeypatch):
    import csv
    from analysis import uniform_wind_figures as uf
    from experiments.open_questions.common import CONTROLLERS
    monkeypatch.setattr(uf, "FIG", tmp_path / "figures")
    rows = []
    for c in CONTROLLERS:
        rows.append(_fig_row(c, None, 0.0, 0.0, kind="scale"))               # perfect: never counted
        rows.append(_fig_row(c, 1, 1.0, 0.0))
        rows.append(_fig_row(c, 2, 1.0, 0.8 if c == "energy" else 0.0))
        rows.append(_fig_row(c, 3, 1.0, 1.5 if c == "energy" else 0.0, reached=c != "energy"))
    fail = {(r["controller"], r["tolerance [s]"]): r for r in uf.failures_by_tolerance(rows)}
    assert fail[("energy", 0.5)]["flights"] == 3                              # error flights only
    assert [fail[("energy", t)]["failures"] for t in uf.TOLERANCES] == [2, 1, 1]
    assert [fail[("Baseline_wind_optimized", t)]["failures"] for t in uf.TOLERANCES] == [0, 0, 0]
    assert fail[("energy", 1.0)]["failures"] == 1                             # 1.5 s breach is the goal miss
    # summary: the same flight in two tables is one row, listing both
    s = uf.summary_rows({"q1": rows[:2], "q2": [dict(rows[1], variant="eta 0.45")]})
    assert len(s) == 2
    assert next(r for r in s if r["seed"] == 1)["question"] == "q1;q2"
    assert next(r for r in s if r["seed"] == 1)["variant"] == "eta 0.45"
    # CSV round trip keeps types
    path = tmp_path / "t.csv"
    uf.write_csv(rows, path)
    back = uf.read_rows(path)
    assert back[0]["seed"] is None and back[1]["seed"] == 1 and back[1]["case_kwargs"] == {}
    assert back[1]["lag"] is True and back[10]["longest limit breach [s]"] == 0.8
    # figures from the helpers
    assert uf.figure_failures(uf.failures_by_tolerance(rows)).exists()
    assert uf.figure_forecast_error(rows).exists()


def test_q6_thin_groups_and_topup():
    from experiments.open_questions import q6_forecast_error as q6
    from experiments.open_questions.common import Kwargs
    base = dict(case="tailwind", case_kwargs=Kwargs(()), kind="both", tau=30.0)
    sav = [base | {"scale": 2.0, "pairs clean": 1, "vs": "a"},
           base | {"scale": 2.0, "pairs clean": 5, "vs": "b"},      # same group: thin vs one baseline is enough
           base | {"scale": 1.0, "pairs clean": 4, "vs": "a"},      # not thin
           base | {"scale": 0.0, "pairs clean": 1, "vs": "a"}]      # perfect forecast: never topped up
    groups = q6.thin_groups(sav)
    assert groups == [("tailwind", Kwargs(()), "both", 2.0, 30.0)]
    fl = q6.topup_flights(groups)
    assert len(fl) == 3 * len(q6.TOPUP_SEEDS)
    assert {f.seed for f in fl} == set(q6.TOPUP_SEEDS) and not set(q6.TOPUP_SEEDS) & {1, 2, 3, 4, 5}
    assert {(f.kind, f.scale, f.tau) for f in fl} == {("both", 2.0, 30.0)}


# ---- final review: report table cells ----
def _tables_module():
    import importlib.util
    from pathlib import Path
    path = Path(__file__).resolve().parents[1] / "reports" / "uniform_wind" / "tables.py"
    spec = importlib.util.spec_from_file_location("uniform_wind_tables", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _sav(per_seed, n=None, neg=0, extra=0.0, b=0, e=0):
    v = list(per_seed.values())
    return {"mean saving [%]": float(np.mean(v)) if v else float("nan"), "savings per seed": per_seed,
            "pairs clean": len(v) + neg if n is None else n, "pairs negative baseline": neg,
            "mean extra energy [J]": extra, "baseline failures": b, "energy failures": e}


def test_table_cell_formats():
    t = _tables_module()
    assert t.cell(None) == "not flown"
    assert t.cell(_sav({None: 2.0}), perfect=True) == "+2.00"                     # n == 1, no failures
    assert t.cell(_sav({None: 2.0}, b=1), perfect=True) == "+2.00 (1; 1/0)"
    assert t.cell(_sav({1: 2.0}, e=1)) == "+2.00 (1; 0/1)"                        # error cell: always counts
    assert t.cell(_sav({1: 0.0, 2: 1.0, 3: 50.0}), flag="q6_zw x") == r"+17.00$^{\dagger}$ (3; 0/0)"
    assert t.cell(_sav({1: 0.0, 2: 1.0, 3: 50.0})) == "+17.00 (3; 0/0)"           # dagger only with flag
    t.DDAGGERED.clear()
    c = t.cell(_sav({1: -2.0, 2: -4.0, 3: -3.0}, neg=1, extra=120.0), flag="q6_wo y", where="here")
    assert t.NEG_BASE_MAX == 0.25
    assert c == "$-$3.00$^{" + chr(92) + "ddagger}$ (4; 0/0)"                  # 1 of 4: a quarter, keeps the %
    assert t.DDAGGERED["q6_wo"] == ["here, 1 of 4 pairs left out, energy MPC +120 J"]
    assert "here, 1 of 4" in t.neg_note_file("q6_wo") and t.neg_note_file("q6_zw") == ""
    assert t.cell(_sav({1: -2.0, 2: -4.0, 3: -3.0, 4: 1.0, 5: 0.0}, neg=2, extra=771.0))         == "not meaningful (energy MPC +771 J) (7; 0/0)"                       # 2 of 7: over a quarter
    assert t.cell(_sav({}, neg=1, extra=1661.0), perfect=True) == "not meaningful (energy MPC +1661 J)"
    assert t.cell(_sav({}, n=0, b=2)) == "-- (0; 2/0)"


def test_eta_forecast_rule_and_flights():
    from experiments.open_questions import eta_forecast as ef
    eta, V, dt = ef.eta_from_forecast("still_air")
    assert eta == pytest.approx(0.449, abs=0.002) and dt > 0
    assert ef.eta_from_forecast("headwind")[0] == pytest.approx(0.4708, abs=1e-4)
    eta1, _, dt1 = ef.eta_from_forecast("rising_uniform", (("wz", 1.0),))
    assert dt1 == 0.0 and eta1 == pytest.approx(0.6, abs=1e-3)      # strong lift: motor off, throttle clipped
    fl = ef.flights()
    assert len(fl) == 4 * (4 * 11 + 11 + 4 * 6)                      # 4 controllers x 79 settings
    fc = [f for f in fl if f.variant == ef.FORECAST]
    assert all(dict(f.controller_kwargs)["eta_ref"] != 0.45 for f in fc if f.case != "still_air")
    assert {f.variant for f in fl if f.controller == "energy"} == {ef.FIXED, ef.FORECAST}


def test_corner_option_and_flights():
    import numpy as np
    from experiments.open_questions import corner
    from flightlab.mpc.energy import EnergyMPC
    from flightlab.wind import cases
    c = cases.get("still_air")
    u0 = np.array([0.18, 0.1])
    default, wide = EnergyMPC(c.forecast, c.goal, u0), EnergyMPC(c.forecast, c.goal, u0, d_eps=10.0)
    assert default.d_eps == 1.0                                       # default unchanged
    xG, zG = c.goal
    assert float(default.distance(xG, zG)) == pytest.approx(0.5, abs=1e-3)   # gap at x_G is d_eps / 2
    assert float(wide.distance(xG, zG)) == pytest.approx(5.0, abs=1e-3)
    assert float(wide.distance(xG - 500, zG)) == pytest.approx(500.05, abs=0.01)  # far away: barely changed
    fl = corner.flights()
    assert len(fl) == 9 * 6 * 4
    e = [f for f in fl if f.controller == "energy"]
    assert {dict(f.controller_kwargs)["d_eps"] for f in e} == {1.0, 10.0}
    assert len({f.path() for f in e}) == len(e)                       # both variants fly, none cached twice
