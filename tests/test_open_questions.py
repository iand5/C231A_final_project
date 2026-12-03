import pytest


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
