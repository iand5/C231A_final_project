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
