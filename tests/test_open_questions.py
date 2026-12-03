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
    log = fly("headwind", "baseline", seed=1, tau=10.0, t_end=2.0, save=False)
    assert log.meta["tau"] == 10.0


# ---- Task 2: limit-breach metrics ----
import numpy as np
from analysis.metrics import limit_breaches, metrics
from energy_mpc.simulator import Log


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
    from energy_mpc.wind import cases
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
    assert "perfect" in Flight("headwind", "baseline").label()
    assert Flight("headwind", "baseline", seed=3, scale=0.0).label() == Flight("headwind", "baseline").label()


def test_clean_savings_counts_failures():
    rows = [_row("baseline", 1, 1000), _row("energy", 1, 900),
            _row("baseline", 2, 1000), _row("energy", 2, 800, reached=False),
            _row("baseline", 3, 1000, within=False), _row("energy", 3, 950)]
    (s,) = clean_savings(rows, ("case",))
    assert s["pairs clean"] == 1 and s["mean saving [%]"] == pytest.approx(10.0)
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
    fl = [Flight("headwind", "baseline", seed=1), Flight("headwind", "baseline", seed=2),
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
    rows = [_row("baseline", 1, 1000), _row("baseline", 1, 990), _row("energy", 1, 900)]
    with pytest.raises(ValueError, match="seed 1"):
        clean_savings(rows, ("case",))


def test_clean_savings_energy_without_baseline():
    (s,) = clean_savings([_row("energy", 1, 900)], ("case",))
    assert s["pairs clean"] == 0 and s["baseline failures"] == 1 and s["energy failures"] == 0


# ---- Task 5: Q1 flight lists ----
def test_q1_flights():
    from experiments.open_questions import q1_lambda as q1
    fl = q1.flights()
    assert len(fl) == 2 * 6 * 4 + 1 * 4                 # still air: perfect only
    assert not any(f.case == "still_air" and f.seed is not None for f in fl)
    assert {f.variant for f in fl if f.controller == "energy"} == {"updating", "fixed 5.11", "fixed forecast"}
    assert all(f.kind == "scale" for f in fl if f.seed is not None)
    assert len(q1.flights(quick=True)) == 4 * 2      # headwind: perfect + seed 1


def test_q1_fixed_forecast_lambda():
    from experiments.open_questions import q1_lambda as q1
    f = next(f for f in q1.flights() if f.case == "headwind" and f.variant == "fixed forecast")
    assert dict(f.controller_kwargs)["lam0"] == pytest.approx(9.2, abs=0.1)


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
    rows = [row("baseline", None, 100.0), row("energy", None, 90.0, "updating"),
            row("baseline", 1, 100.0), row("energy", 1, 80.0, "updating")]
    sav = {s["forecast"]: s["mean saving [%]"] for s in clean_savings(rows, ("case", "forecast"))}
    assert sav == {"perfect": pytest.approx(10.0), "scale error": pytest.approx(20.0)}


def test_q1_oracle_flights(monkeypatch):
    from types import SimpleNamespace
    from experiments.open_questions import q1_lambda as q1
    from energy_mpc.model.speed_to_fly import best_energy_per_meter
    monkeypatch.setattr(q1, "load_log", lambda f: SimpleNamespace(
        w=np.array([[-6.0, 0.0], [-4.0, 0.0]])))
    base = lambda case, seed: {"case": case, "controller": "baseline", "seed": seed, "scale": 1.0,
                               "kind": "scale", "tau": 30.0, "lag": True, "t_end": 600.0, "error": ""}
    rows = [base("headwind", None), base("headwind", 2), base("still_air", None), base("tailwind", 3)]
    out = q1.oracle_flights(rows)
    assert [(f.case, f.seed) for f in out] == [("headwind", 2), ("tailwind", 3)]
    assert all(f.variant == "oracle" and f.controller == "energy" for f in out)
    kw = dict(out[0].controller_kwargs)
    assert kw["update_lambda"] is False
    assert kw["lam0"] == pytest.approx(float(best_energy_per_meter(-5.0)), abs=1e-3)


# ---- Task 6: Q2 / Q3 flight lists ----
def test_q2_flights():
    from experiments.open_questions import q2_eta_ref as q2
    fl = q2.flights()
    assert len(fl) == 3 * 4
    assert all(f.perfect for f in fl)
    etas = {dict(f.controller_kwargs)["eta_ref"] for f in fl if f.controller == "energy"}
    assert etas == {0.35, 0.45, 0.6}
    assert len(q2.flights(quick=True)) == 4


def test_q3_flights():
    from experiments.open_questions import q3_window as q3
    fl = q3.flights()
    assert len(fl) == 3 * 2 * 3
    assert all(f.perfect for f in fl)
    for case in {f.case for f in fl}:
        en = {dict(f.controller_kwargs)["N"] for f in fl if f.case == case and f.controller == "energy"}
        for b in (f for f in fl if f.case == case and f.controller == "baseline"):
            assert dict(b.controller_kwargs)["N"] in en
    assert len(q3.flights(quick=True)) % 2 == 0
