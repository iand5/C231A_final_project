"""The CasADi model matches the doc's equations and the cruise numbers."""
import numpy as np
import pytest

from energy_mpc.model import eta_ref, make_rk4_step, params as P, trim
from energy_mpc.model.dynamics import battery_power_np, f_np
from energy_mpc.wind import WindField


def f_reference(s, u, w, wdot):
    """Independent NumPy copy of the equations in docs/model_and_mpc.md."""
    x, z, V, g = s
    dt, a = u
    qbar = 0.5 * P.RHO * V**2
    L = qbar * P.S * (P.CL0 + P.CLA * a)
    D = qbar * P.S * (P.CD0 + P.CDA * a + P.CDA2 * a**2)
    Vd = V + dt * (P.K_M - V)
    T = P.RHO * P.S_P * P.ETA_P * Vd * (Vd - V)
    awV = wdot[0] * np.cos(g) + wdot[1] * np.sin(g)
    awg = -wdot[0] * np.sin(g) + wdot[1] * np.cos(g)
    return np.array([V * np.cos(g) + w[0], V * np.sin(g) + w[1],
                     (T * np.cos(a) - D) / P.M - P.G * np.sin(g) - awV,
                     (T * np.sin(a) + L) / (P.M * V) - P.G * np.cos(g) / V - awg / V])


def test_f_matches_reference():
    rng = np.random.default_rng(0)
    for _ in range(50):
        s = [rng.uniform(0, 1500), rng.uniform(20, 300), rng.uniform(10, 28), rng.uniform(-0.5, 0.5)]
        u = [rng.uniform(0, 1), rng.uniform(P.ALPHA_MIN, P.ALPHA_MAX)]
        w, wd = rng.normal(0, 5, 2), rng.normal(0, 1, 2)
        np.testing.assert_allclose(f_np(s, u, w, wd), f_reference(s, u, w, wd), rtol=1e-12, atol=1e-12)


def test_cruise_numbers():
    a, dt = trim(P.V_C)
    Pb = battery_power_np(P.V_C, dt)
    assert np.rad2deg(a) == pytest.approx(5.4, abs=0.1)
    assert dt == pytest.approx(0.19, abs=0.01)
    assert Pb / P.V_C == pytest.approx(P.LAMBDA_0, abs=0.01)
    assert eta_ref(P.V_C, dt) == pytest.approx(P.ETA_REF, abs=0.01)


def test_rk4_step_matches_manual_rk4():
    fd = make_rk4_step(WindField(), P.DT)
    s, u, h = np.array([0.0, 100.0, 15.0, 0.1]), np.array([0.3, 0.05]), P.DT
    k1 = f_np(s, u)
    k2 = f_np(s + h / 2 * k1, u)
    k3 = f_np(s + h / 2 * k2, u)
    k4 = f_np(s + h * k3, u)
    np.testing.assert_allclose(np.array(fd(s, u)).ravel(), s + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4),
                               rtol=1e-12)
