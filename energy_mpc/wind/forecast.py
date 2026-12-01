"""
Wind forecast w_f(x, z): a sum of smooth pieces (docs/model_and_mpc.md, section 1).

Signs: w_x > 0 is a tailwind (blowing toward the goal, +x); w_z > 0 is rising air.

Every piece must be smooth (no if-statements, abs, min/max or table lookups), because IPOPT follows
derivatives along the predicted path. Write custom pieces with CasADi math (ca.exp, ca.tanh,
ca.sin, ...), never NumPy, so the same formula runs in the simulator and the controller:

    import casadi as ca
    from energy_mpc.wind import Custom, Uniform, WindField

    gust = Custom(lambda x, z: (2.0 * ca.sin(x / 200.0), 0.0), label="wavy tailwind")
    field = WindField(Uniform(wx=-3.0), gust)
    field(400.0, 100.0)      # -> (w, J): wind [w_x, w_z] and its Jacobian d(w)/d(x, z)

Check a new field with:  python -m energy_mpc.wind.check
"""
from dataclasses import dataclass
from typing import Callable

import casadi as ca
import numpy as np


@dataclass
class Uniform:
    """Same wind everywhere. wx < 0 is a headwind."""
    wx: float = 0.0
    wz: float = 0.0

    def __call__(self, x, z):
        return self.wx, self.wz


@dataclass
class Bump:
    """Rising (strength > 0) or sinking (strength < 0) air: a smooth column of vertical wind.

    w_z = strength * exp(-((x - x_c) / width)^2 / 2), at all altitudes.
    """
    x_c: float
    width: float
    strength: float

    def __call__(self, x, z):
        return 0.0, self.strength * ca.exp(-0.5 * ((x - self.x_c) / self.width) ** 2)


@dataclass
class Shear:
    """Horizontal wind that changes with altitude: w_x = gradient * (z - z_ref).

    gradient > 0 with a tailwind base (or < 0 with a headwind base) makes the wind stronger higher up.
    """
    gradient: float           # [1/s], e.g. 0.02 = +2 m/s per 100 m
    z_ref: float = 100.0

    def __call__(self, x, z):
        return self.gradient * (z - self.z_ref), 0.0


@dataclass
class RouteChange:
    """Smooth switch in horizontal wind along the route: adds delta_wx after x_c.

    w_x = delta_wx * (1 + tanh((x - x_c) / width)) / 2
    """
    x_c: float
    width: float
    delta_wx: float

    def __call__(self, x, z):
        return self.delta_wx * 0.5 * (1 + ca.tanh((x - self.x_c) / self.width)), 0.0


@dataclass
class Custom:
    """Any smooth formula fn(x, z) -> (w_x, w_z), written with CasADi math."""
    fn: Callable
    label: str = "custom"

    def __call__(self, x, z):
        return self.fn(x, z)


class WindField:
    """Forecast wind: the sum of its pieces."""

    def __init__(self, *pieces):
        self.pieces = list(pieces)
        self._fun = None

    def expr(self, x, z):
        """[w_x; w_z] as a CasADi expression of symbols x, z."""
        wx, wz = ca.SX(0), ca.SX(0)
        for p in self.pieces:
            px, pz = p(x, z)
            wx, wz = wx + px, wz + pz
        return ca.vertcat(wx, wz)

    def function(self):
        """CasADi Function (x, z) -> (w, J), built once."""
        if self._fun is None:
            x, z = ca.SX.sym("x"), ca.SX.sym("z")
            w = self.expr(x, z)
            self._fun = ca.Function("w_f", [x, z], [w, ca.jacobian(w, ca.vertcat(x, z))],
                                    ["x", "z"], ["w", "J"])
        return self._fun

    def __call__(self, x, z):
        """Numeric (w, J) at one point: w shape (2,), J shape (2, 2)."""
        w, J = self.function()(x, z)
        return np.array(w).ravel(), np.array(J)

    def grid(self, xs, zs):
        """w_x, w_z on a grid: arrays of shape (len(zs), len(xs))."""
        F = self.function().map(len(xs))
        WX, WZ = np.zeros((len(zs), len(xs))), np.zeros((len(zs), len(xs)))
        for i, z in enumerate(zs):
            w = np.array(F(np.asarray(xs)[None, :], np.full((1, len(xs)), z))[0])
            WX[i], WZ[i] = w[0], w[1]
        return WX, WZ

    def __repr__(self):
        return "WindField(" + ", ".join(repr(p) for p in self.pieces) + ")"
