"""The two controllers: BaselineMPC (track the best speed for the wind) and EnergyMPC (minimize energy)."""
from .baseline import BaselineMPC
from .common import MPCBase
from .energy import EnergyMPC

CONTROLLERS = {"baseline": BaselineMPC, "energy": EnergyMPC}
