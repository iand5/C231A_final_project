"""The simulated plane: holds trim, obeys Newton's law in changing wind, stops at the goal."""
import numpy as np
import pytest

from energy_mpc import Simulator
from energy_mpc.model import params as P, trim_state
from energy_mpc.model.dynamics import battery_power_np, lift_drag, thrust
from energy_mpc.wind import ErrorModel, cases

S0, U0 = trim_state(P.V_C)


def hold(t, s):
    return U0


def test_trim_holds_in_still_air():
    case = cases.get("still_air")
    log = Simulator(case.forecast).run(hold, S0, case.goal, t_end=60.0)
    assert np.ptp(log.s[:, 2]) < 1e-8 and np.ptp(log.s[:, 1]) < 1e-6
    assert log.E_b[-1] == pytest.approx(battery_power_np(P.V_C, U0[0]) * 60.0, rel=1e-9)


def test_uniform_headwind_only_changes_ground_speed():
    case = cases.get("headwind")
    log = Simulator(case.forecast).run(hold, S0, case.goal, t_end=30.0)
    assert np.ptp(log.s[:, 2]) < 1e-8
    assert (log.s[-1, 0] - log.s[0, 0]) / 30.0 == pytest.approx(P.V_C - 8.0)


def test_reaches_goal_in_still_air():
    case = cases.get("still_air")
    log = Simulator(case.forecast).run(hold, S0, case.goal)
    assert log.reached
    assert np.hypot(log.s[-1, 0] - case.goal[0], log.s[-1, 1] - case.goal[1]) <= P.R_G
    assert log.summary()["energy per meter gained [J/m]"] == pytest.approx(P.LAMBDA_0, abs=0.02)


def test_newton_holds_in_changing_wind():
    """Ground acceleration (finite differences of V e_gamma + w) must equal forces / mass.
    This checks the wind-rate terms, including the drifting errors."""
    case = cases.get("mixed")
    log = Simulator(case.forecast, ErrorModel().sample(5, 100.0)).run(hold, case.s0, case.goal,
                                                                      t_end=40.0)
    x, z, V, g = log.s.T
    vg = np.column_stack([V * np.cos(g), V * np.sin(g)]) + log.w
    h = log.t[1] - log.t[0]
    acc = (vg[2:] - vg[:-2]) / (2 * h)
    i = slice(1, -1)
    L, D = lift_drag(V[i], U0[1])
    T, _ = thrust(V[i], U0[0])
    a, gi = U0[1], g[i]
    F = (np.column_stack([T * np.cos(gi + a), T * np.sin(gi + a)])
         + np.column_stack([-L * np.sin(gi), L * np.cos(gi)])
         - np.column_stack([D * np.cos(gi), D * np.sin(gi)]))
    F[:, 1] -= P.M * P.G
    # Skip points on the 0.5 s error grid: the error rates jump there, so the central difference
    # (not the model) is off by O(h * jump).
    tt = log.t[i]
    off_grid = np.abs(tt / 0.5 - np.round(tt / 0.5)) * 0.5 > 1e-3
    np.testing.assert_allclose(acc[off_grid], F[off_grid] / P.M, atol=1e-3)


def test_same_seed_same_flight():
    case = cases.get("rising_air")
    runs = [Simulator(case.forecast, ErrorModel().sample(11)).run(hold, case.s0, case.goal,
                                                                  t_end=20.0) for _ in range(2)]
    np.testing.assert_array_equal(runs[0].s, runs[1].s)
