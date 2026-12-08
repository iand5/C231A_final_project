"""Checks of the custom-wind study pieces: the fields, the matched eta_ref and the scheduled energy MPC."""
import numpy as np
import pytest

from experiments.custom.eta import ScheduledEnergyMPC, eta_for_flight, matched_eta
from experiments.custom.fields import NAMES, case, field
from flightlab.model import params as P, trim_state
from flightlab.mpc import EnergyMPC


def test_matched_eta_still_air_is_the_cruise_value():
    assert matched_eta(0.0, 0.0) == pytest.approx(P.ETA_REF, abs=0.002)


def test_matched_eta_matches_uniform_wind_study():
    # values from Eric's uniform-wind report: headwind 6 -> 0.471, tailwind 8 -> 0.433,
    # rising 0.5 -> 0.495, sinking 0.5 -> 0.440
    for w, e in [((-6, 0), 0.471), ((8, 0), 0.433), ((0, 0.5), 0.495), ((0, -0.5), 0.440)]:
        assert matched_eta(*w) == pytest.approx(e, abs=0.002)


@pytest.mark.parametrize("name", NAMES)
def test_fields_are_finite_and_smooth(name):
    f = field(name)
    for x in np.linspace(0, 1500, 31):
        for z in (60.0, 100.0, 160.0):
            w, J = f(x, z)
            assert np.all(np.isfinite(w)) and np.all(np.isfinite(J))
            assert abs(w[0]) <= 8.0 and abs(w[1]) <= 3.0


def test_front_turns_headwind_into_tailwind():
    f = field("front")
    assert f(0.0, 100.0)[0][0] == pytest.approx(-5.0, abs=0.01)
    assert f(1500.0, 100.0)[0][0] == pytest.approx(6.0, abs=0.01)


def test_shift_moves_the_features():
    true, moved = field("front_lift"), field("front_lift", shift=150.0)
    assert moved(650.0, 100.0)[0][1] == pytest.approx(true(500.0, 100.0)[0][1])
    assert case("street", 100.0).forecast(400.0, 100.0)[0][1] == pytest.approx(
        field("street")(300.0, 100.0)[0][1])


def test_per_flight_eta_in_a_front_averages_out():
    # the headwind half wants more than 0.45 and the tailwind half less: the average is near 0.45
    assert eta_for_flight(field("front"), (1500.0, 100.0), 100.0) == pytest.approx(0.45, abs=0.01)


def test_fixed_schedule_is_the_team_energy_mpc():
    c = case("front")
    s0, u0 = trim_state(P.V_C)
    a = EnergyMPC(c.forecast, c.goal, u0)(0.0, s0)
    b = ScheduledEnergyMPC(c.forecast, c.goal, u0, schedule="fixed")(0.0, s0)
    assert np.allclose(a, b, atol=1e-6)


def test_replan_schedule_follows_the_wind():
    c = case("front")
    s0, u0 = trim_state(P.V_C)
    mpc = ScheduledEnergyMPC(c.forecast, c.goal, u0, schedule="replan")
    mpc(0.0, s0)
    early = mpc.rows[-1]["eta_ref"]
    mpc.plan_S = None                    # a fresh start further along, in the tailwind
    mpc(0.0, np.array([1200.0, 100.0, P.V_C, 0.0]))
    late = mpc.rows[-1]["eta_ref"]
    assert early == pytest.approx(matched_eta(-5.0, 0.0), abs=0.003)
    assert late == pytest.approx(matched_eta(6.0, 0.0), abs=0.003)
    assert early > P.ETA_REF > late


def test_speed_margin_variant_plans_slower_limit_and_restores_the_constant():
    import flightlab.mpc.common as common
    from experiments.custom.study import make_controller
    c = case("front_lift")
    s0, u0 = trim_state(P.V_C)
    before = common.V_BACKOFF
    mpc = make_controller("Ereplan_m", c.forecast, c.goal, u0)
    assert common.V_BACKOFF == before
    for x in np.linspace(0.0, 150.0, 4):          # into the column: plans keep 0.8 m/s of margin
        mpc(0.0, np.array([x, 100.0, P.V_C, 0.0]))
        assert mpc.plan_S[2, 1:].min() >= P.V_MIN + 0.8 - 1e-3


def test_sweep_flies_every_wind_at_each_fixed_value():
    from experiments.custom.fields import NAMES
    from experiments.custom.study import SWEEP, fixed_name, make_controller, specs
    sw = specs(("sweep",))
    assert len(sw) == len(NAMES) * len(SWEEP)
    assert {s.controller for s in sw} == {fixed_name(v) for v in SWEEP}
    c = case("street")
    _, u0 = trim_state(P.V_C)
    mpc = make_controller(fixed_name(0.47), c.forecast, c.goal, u0)
    assert mpc.eta_ref == pytest.approx(0.47)
    mpc(0.0, np.array([0.0, 100.0, P.V_C, 0.0]))
    assert mpc.log()["eta_ref"][-1] == pytest.approx(0.47)
