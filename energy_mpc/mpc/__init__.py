"""The controllers: three tracking baselines (zero-wind optimized, wind optimized, forecast-wind
optimized) and EnergyMPC."""
from .baseline import (BaselineForecastWindOptimized, BaselineMPC, BaselineWindOptimized,
                       BaselineZeroWindOptimized)
from .common import MPCBase
from .energy import EnergyMPC

CONTROLLERS = {"Baseline_zero_wind_optimized": BaselineZeroWindOptimized,
               "Baseline_wind_optimized": BaselineWindOptimized,
               "Baseline_forecast_wind_optimized": BaselineForecastWindOptimized,
               "energy": EnergyMPC}
DEFAULT_CONTROLLERS = ["Baseline_zero_wind_optimized", "Baseline_wind_optimized", "energy"]
