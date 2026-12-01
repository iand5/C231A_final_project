"""Forecast pieces, their derivatives, the drifting errors, and the test cases."""
import casadi as ca
import numpy as np
import pytest

from energy_mpc.wind import (Bump, Custom, ErrorModel, RouteChange, Shear, Uniform, WindField,
                             cases)
from energy_mpc.wind.check import check_field


def test_pieces():
    assert WindField(Uniform(-3.0, 1.0))(0, 0)[0] == pytest.approx([-3.0, 1.0])
    b = WindField(Bump(500.0, 100.0, 2.0))
    assert b(500.0, 50.0)[0][1] == pytest.approx(2.0)
    assert b(600.0, 50.0)[0][1] == pytest.approx(2.0 * np.exp(-0.5))
    r = WindField(RouteChange(900.0, 50.0, 10.0))
    assert r(0.0, 0.0)[0][0] == pytest.approx(0.0, abs=1e-6)
    assert r(900.0, 0.0)[0][0] == pytest.approx(5.0)
    assert r(2000.0, 0.0)[0][0] == pytest.approx(10.0, abs=1e-6)
    assert WindField(Shear(0.02, 100.0))(0.0, 200.0)[0][0] == pytest.approx(2.0)


def test_jacobian_matches_finite_differences():
    field = WindField(Uniform(-5.0), RouteChange(900.0, 80.0, 10.0), Shear(0.01), Bump(500, 80, 2),
                      Custom(lambda x, z: (ca.sin(x / 200.0), 0.5 * ca.cos(z / 50.0))))
    h = 1e-5
    for x, z in [(450.0, 120.0), (880.0, 60.0), (1300.0, 250.0)]:
        _, J = field(x, z)
        Jfd = np.column_stack([(field(x + h, z)[0] - field(x - h, z)[0]) / (2 * h),
                               (field(x, z + h)[0] - field(x, z - h)[0]) / (2 * h)])
        np.testing.assert_allclose(J, Jfd, atol=1e-7)


def test_errors_repeatable_and_seeded():
    m = ErrorModel()
    a, b, c = m.sample(7, 200.0), m.sample(7, 200.0), m.sample(8, 200.0)
    np.testing.assert_array_equal(a.Q, b.Q)
    assert not np.allclose(a.Q, c.Q)
    assert np.all(ErrorModel.none().sample(1, 100.0).Q == 0)


def test_errors_size_and_drift_time():
    m = ErrorModel(tau=30.0, dt=0.5)
    Q = m.sample(1, 300_000.0).Q
    np.testing.assert_allclose(Q.std(axis=0), m.sigma, rtol=0.05)
    lag = int(m.tau / m.dt)        # correlation after one tau should be about e^-1
    corr = [np.corrcoef(Q[:-lag, i], Q[lag:, i])[0, 1] for i in range(4)]
    np.testing.assert_allclose(corr, np.exp(-1), atol=0.05)


def test_errors_interpolate_continuously():
    tr = ErrorModel().sample(3, 50.0)
    np.testing.assert_allclose(tr.at(5.0)[0], tr.Q[10])
    np.testing.assert_allclose(tr.at(5.0 - 1e-9)[0], tr.at(5.0 + 1e-9)[0], atol=1e-6)
    q0, qd = tr.at(5.1)
    np.testing.assert_allclose(tr.at(5.2)[0], q0 + 0.1 * qd)
    with pytest.raises(ValueError):
        tr.at(60.0)


@pytest.mark.parametrize("name", list(cases.CASES))
def test_cases_are_flyable(name):
    case = cases.get(name)
    _, problems = check_field(case.forecast)
    assert not [p for p in problems if p.startswith("ERROR")]
