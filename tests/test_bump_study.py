"""Checks of the rising- and sinking-air study (experiments/bump_study.py)."""
import numpy as np
import pytest

from experiments import bump_study as B
from flightlab.model import params as P


def test_every_flight_has_its_own_file():
    sp = B.specs()
    keys = [s.key for s in sp]
    assert len(keys) == len(set(keys))
    assert {s.group for s in sp} == {"headline", "shape", "lambda", "eta", "horizon", "goal",
                                     "errors", "mismatch", "optimum", "tuned", "matched", "tau"}


def test_groups_filter():
    assert all(s.group == "eta" for s in B.specs(["eta"]))
    assert len(B.specs(["eta"])) == 20          # 10 values x 2 cases, energy MPC only


def wz(field, x):
    return float(field(x, 100.0)[0][1])


def test_column_sign_and_place():
    real, belief = B.Spec("t", "rising", "energy").fields()
    assert wz(real, 750.0) == pytest.approx(3.0) and wz(belief, 750.0) == pytest.approx(3.0)
    real, _ = B.Spec("t", "sinking", "energy", strength=2.0, x_c=300.0).fields()
    assert wz(real, 300.0) == pytest.approx(-2.0)
    assert abs(wz(real, 750.0)) < 1e-3


def test_mismatch_fields():
    real, belief = B.Spec("t", "rising", "energy", belief="shift100").fields()
    assert wz(real, 750.0) == pytest.approx(3.0)
    assert wz(belief, 850.0) == pytest.approx(3.0)        # forecast column 100 m further on
    real, belief = B.Spec("t", "rising", "energy", belief="missing").fields()
    assert wz(real, 750.0) == 0.0 and wz(belief, 750.0) == pytest.approx(3.0)
    real, belief = B.Spec("t", "rising", "energy", belief="surprise").fields()
    assert wz(real, 750.0) == pytest.approx(3.0) and wz(belief, 750.0) == 0.0


def test_goal_offset():
    assert B.Spec("t", "rising", "energy", dz=-50.0).goal == (1500.0, 50.0)


class FakeLog:
    def __init__(self, s, goal=(1500.0, 100.0), dt=0.02):
        self.s, self.goal = np.asarray(s, float), goal
        self.t = dt * np.arange(len(self.s))


def test_breach_time_counts_each_limit():
    ok = [0.0, 100.0, 12.0, 0.0]
    rows = [ok, ok, [10.0, 100.0, P.V_MIN - 0.1, 0.0],            # too slow
            [20.0, 100.0, 12.0, P.GAMMA_MAX + 0.01],               # too steep
            [1490.0, 100.0 + P.R_G / 2 + 3.5, 12.0, 0.0],          # outside the goal cone
            [1490.0, 100.0 + P.R_G / 2 + 1.5, 12.0, 0.0],          # on its edge: within CONE_TOL
            ok]
    assert B.breach_time(FakeLog(rows)) == pytest.approx(3 * 0.02)
    assert B.breach_time(FakeLog([ok] * 5)) == 0.0


def test_trip_optimum_in_nearly_still_air(tmp_path, monkeypatch):
    """With almost no wind the least-energy trip is level cruise at the best-range speed."""
    monkeypatch.setattr(B, "OUT", tmp_path)
    o = B.trip_optimum(B.Spec("optimum", "rising", "optimum", strength=1e-3), n=120)
    assert o["ok"]
    cruise = P.LAMBDA_0 * (B.ROUTE - P.R_G)
    assert o["E_b"] == pytest.approx(cruise, rel=0.005)
    assert o["E_b"] <= cruise * 1.001                     # never worse than level cruise
    assert np.ptp(o["s"][:, 1]) < 2.0                     # stays level


def test_marginal_efficiency_matches_trim():
    from flightlab.model.trim import eta_ref, trim
    _, dt = trim(P.V_C)
    assert B.marginal_efficiency(P.V_C, dt) == pytest.approx(eta_ref(P.V_C, dt), rel=1e-4)
    assert B.marginal_efficiency(P.V_C, dt) == pytest.approx(P.ETA_REF, abs=0.002)
    assert B.marginal_efficiency(12.0, 0.0) == pytest.approx(P.ETA_0)


def test_tau_changes_the_errors_and_the_file():
    a = B.Spec("t", "rising", "energy", seed=1, scale=1.0)
    b = B.Spec("t", "rising", "energy", seed=1, scale=1.0, tau=90.0)
    assert a.key != b.key and "tau" not in a.key and b.key.endswith("tau90")
    assert {s.tau for s in B.specs(["tau"])} == set(B.TAUS)
    assert len(B.specs(["tau"])) == 70          # 2 values x 5 seeds x (3 controllers x 2 cases + 1)
