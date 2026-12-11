"""Checks of the wind-shear study pieces: the fields, the beliefs and the altitude-aware price."""
import numpy as np
import pytest

from experiments.shear.altitude_price import AltitudePriceEnergyMPC, _e_star
from experiments.shear.fields import BELIEFS, NAMES, case, field, gradient
from flightlab.model import params as P, trim_state
from flightlab.model.speed_to_fly import best_energy_per_meter


@pytest.mark.parametrize("name", NAMES)
def test_wind_grows_linearly_from_zero_at_the_ground(name):
    f = field(name)
    w0, _ = f(500.0, 0.0)
    w100, J = f(500.0, 100.0)
    w200, _ = f(500.0, 200.0)
    sign = 1.0 if name.startswith("tail") else -1.0
    assert w0[0] == pytest.approx(0.0, abs=1e-12)
    assert w100[0] == pytest.approx(sign * float(name[4:]))
    assert w200[0] == pytest.approx(2 * w100[0])
    assert J[0, 1] == pytest.approx(gradient(name))         # d w_x / dz
    assert w100[1] == 0.0 and J[0, 0] == 0.0                # no vertical wind, nothing along x


def test_beliefs_agree_at_cruise_altitude_except_the_gradient():
    for b in BELIEFS:
        w, _ = field("head4", b)(0.0, 100.0)
        expect = {"true": -4.0, "uniform": -4.0, "half": -2.0, "x1.5": -6.0}[b]
        assert w[0] == pytest.approx(expect)
    w, _ = field("head4", "uniform")(0.0, 30.0)
    assert w[0] == pytest.approx(-4.0)                      # the uniform belief misses the shear


def test_case_goal_is_the_common_route():
    c = case("tail2")
    assert c.goal == pytest.approx((1500.0, 100.0))


def test_e_star_matches_the_speed_to_fly_table():
    f = _e_star()
    for w in (-8.0, -4.0, 0.0, 4.0):
        assert float(f(w)) == pytest.approx(float(np.ravel(best_energy_per_meter(w, 0.0))[0]), rel=1e-3)
    assert float(f(-6.0)) > float(f(0.0)) > float(f(6.0))   # headwind meters cost more


def test_altitude_price_mpc_solves_one_step():
    c = case("head4")
    s0, u0 = trim_state(P.V_C, 100.0, 0.0)
    mpc = AltitudePriceEnergyMPC(c.forecast, c.goal, u0, schedule="fixed", eta_ref=0.45)
    u = mpc(0.0, s0)
    assert np.all(np.isfinite(u))
    assert mpc.log()["iterations"][0] > 0
