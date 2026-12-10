"""The controllers, the speed-to-fly table, the actuator lag, saving runs, and the fair-energy metric."""
import numpy as np
import pytest

from analysis.metrics import metrics
from flightlab import Log, Simulator
from flightlab.model import params as P, trim_state
from flightlab.model.dynamics import mech_energy
from flightlab.model.speed_to_fly import best_speed
from flightlab.mpc import EnergyMPC, BaselineZeroWindOptimized, BaselineWindOptimized
from flightlab.wind import WindField
from flightlab.wind.forecast import Uniform

S0, U0 = trim_state(P.V_C)


def test_speed_to_fly():
    assert best_speed(0.0, 0.0) == pytest.approx(P.V_C, abs=0.15)
    assert best_speed(-6.0, 0.0) == pytest.approx(14.8, abs=0.2)       # faster into a headwind
    assert best_speed(8.0, 0.0) < best_speed(0.0, 0.0)                 # slower with a tailwind
    assert best_speed(0.0, -2.0) > best_speed(0.0, 0.0)                # faster through sinking air


def test_actuator_lag_is_first_order():
    sim = Simulator(WindField(), lag=(0.2, 0.3))
    u_cmd, ua, s, t = U0 + np.array([0.2, 0.02]), U0.copy(), S0.copy(), 0.0
    for _ in range(15):                                                 # 0.3 s
        s, _, ua = sim.substep(s, u_cmd, t, ua)
        t += sim.dt_sub
    expected = u_cmd + (U0 - u_cmd) * np.exp(-0.3 / np.array([0.2, 0.3]))
    np.testing.assert_allclose(ua, expected, rtol=1e-12)


def test_log_save_and_load(tmp_path):
    log = Simulator(WindField()).run(lambda t, s: U0, S0, (1500.0, 100.0), u0=U0, t_end=2.0)
    log.ctrl, log.meta = {"lambda": np.arange(4.0)}, {"case": "still_air", "seed": None}
    log.save(tmp_path / "run.npz")
    back = Log.load(tmp_path / "run.npz")
    np.testing.assert_array_equal(back.s, log.s)
    np.testing.assert_array_equal(back.ctrl["lambda"], log.ctrl["lambda"])
    assert back.meta == log.meta and back.end == log.end and back.goal == log.goal


def test_fair_energy_prices_lost_height():
    log = Simulator(WindField()).run(lambda t, s: U0, S0, (1500.0, 100.0), u0=U0, t_end=2.0)
    log.s = log.s.copy()
    log.s[-1, 1] -= 10.0                                               # pretend it ended 10 m lower
    m = metrics(log)
    assert m["fair energy [J]"] == pytest.approx(log.E_b[-1] + P.M * P.G * 10.0 / P.ETA_REF, rel=1e-9)


def test_baseline_holds_cruise_in_still_air():
    mpc = BaselineZeroWindOptimized(WindField(), (1500.0, 100.0), U0)
    log = Simulator(WindField()).run(mpc, S0, (1500.0, 100.0), u0=U0, t_end=20.0)
    assert np.abs(log.s[:, 2] - P.V_C).max() < 0.2
    assert np.abs(log.s[:, 1] - 100.0).max() < 1.0
    assert all(mpc.log()["success"])


def reversals(y, tol):
    """Changes of direction of y larger than tol (a count of oscillation)."""
    n, ext, up = 0, y[0], None
    for v in y[1:]:
        if up is None:
            if abs(v - ext) > tol:
                up, ext = v > ext, v
        elif (v > ext) == up:
            ext = v
        elif abs(v - ext) > tol:
            n, up, ext = n + 1, not up, v
    return n


@pytest.mark.parametrize("dz", [50.0, -50.0])
def test_zero_wind_baseline_follows_the_straight_line_to_the_goal(dz):
    """Still air, goal higher or lower than the start: V_C, on the line, no oscillation."""
    goal = (1500.0, 100.0 + dz)
    mpc = BaselineZeroWindOptimized(WindField(), goal, U0)
    log = Simulator(WindField()).run(mpc, S0, goal, u0=U0)
    x, z, V, gam = log.s.T
    assert log.reached and all(mpc.log()["success"])
    assert np.abs(z - (100.0 + dz * x / 1500.0)).max() < 0.5           # on the line
    assert np.abs(V - P.V_C).max() < 0.15                              # best-range speed
    assert V[log.t > 10].mean() == pytest.approx(P.V_C, abs=0.02)
    assert reversals(np.rad2deg(gam), 0.1) <= 2                        # one turn onto the line
    assert reversals(np.rad2deg(log.u_act[:, 1]), 0.1) <= 2
    assert reversals(log.u_act[:, 0], 0.01) <= 2


def test_zero_wind_baseline_does_not_oscillate_in_strong_rising_air():
    """A wide 3 m/s rising column: the plane cannot hold both the line and the speed (the motor is
    off and it still climbs). It must leave the line smoothly, not swing up and down."""
    from flightlab.wind.forecast import Bump
    lift, goal = WindField(Bump(750.0, 200.0, 3.0)), (1500.0, 100.0)
    mpc = BaselineZeroWindOptimized(lift, goal, U0)
    log = Simulator(lift).run(mpc, S0, goal, u0=U0)
    gam = np.rad2deg(log.s[:, 3])
    assert log.reached
    assert np.abs(gam).max() < 15.0
    assert reversals(gam, 1.0) <= 3


def test_wind_baselines_still_hold_the_goal_altitude():
    assert BaselineWindOptimized(WindField(), (1500.0, 150.0), U0).path == "level"
    assert BaselineZeroWindOptimized(WindField(), (1500.0, 150.0), U0).path == "line"


def test_measured_wind_baseline_averages_recent_samples():
    mpc = BaselineWindOptimized(WindField(), (1500.0, 100.0), U0, window=4)
    for k in range(6):                                                  # only the last 4 count
        mpc.measure(0.5 * k, S0, np.array([-6.0 if k >= 2 else 10.0, 0.0]))
    np.testing.assert_allclose(mpc.speed_reference(None), best_speed(-6.0, 0.0))
    fixed = BaselineZeroWindOptimized(WindField(), (1500.0, 100.0), U0)
    np.testing.assert_allclose(fixed.speed_reference(None), P.V_C)


def test_measured_wind_baseline_speeds_up_in_a_headwind():
    head = WindField(Uniform(wx=-6.0))
    mpc = BaselineWindOptimized(WindField(), (1500.0, 100.0), U0)          # no forecast of the wind
    log = Simulator(head).run(mpc, S0, (1500.0, 100.0), u0=U0, t_end=30.0)
    assert log.s[-1, 2] == pytest.approx(best_speed(-6.0, 0.0), abs=0.3)


def test_flightlab_reaches_a_near_goal_at_best_range_speed():
    goal = (400.0, 100.0)
    mpc = EnergyMPC(WindField(), goal, U0)
    log = Simulator(WindField()).run(mpc, S0, goal, u0=U0, t_end=60.0)
    assert log.reached
    c = mpc.log()
    assert all(c["success"])
    mid = log.s[(log.t > 5) & (log.t < 20), 2]
    assert mid.mean() == pytest.approx(P.V_C, abs=0.5)                  # settles near best range
    assert 4.0 < c["lambda"][10] < 6.0
