"""
Test cases 1-6 from SCOPE.md (case 7 is the forecast-error sweep over these). Each case is a forecast
wind field plus a start state and a goal point. Add your own with a new function and an entry in CASES.

Initial wind sizes are "strong" for the X8: headwind 6 m/s, tailwind 8 m/s (cruise is 12.35 m/s),
vertical bumps up to about 3 m/s. Route: 1500 m at 100 m altitude (to be confirmed).
"""
from dataclasses import dataclass, field as dc_field

import numpy as np

from ..model import params as P
from .forecast import Bump, RouteChange, Shear, Uniform, WindField

ROUTE_LENGTH = 1500.0     # [m]
Z_CRUISE = 100.0          # [m]


@dataclass
class Case:
    name: str
    description: str
    forecast: WindField
    goal: tuple = (ROUTE_LENGTH, Z_CRUISE)                  # (x_G, z_G) [m]
    s0: np.ndarray = dc_field(default_factory=lambda: np.array([0.0, Z_CRUISE, P.V_C, 0.0]))


def _uniform_goal(goal_dz, description):
    """Goal at Z_CRUISE + goal_dz; the description mentions the offset only when it is nonzero."""
    if goal_dz != 0.0:
        description = description.rstrip(".") + f", goal {goal_dz:+g} m."
    return description, (ROUTE_LENGTH, Z_CRUISE + goal_dz)


def still_air(goal_dz=0.0):
    description, goal = _uniform_goal(goal_dz, "1. No wind. Energy MPC should settle near 12.35 m/s.")
    return Case("still_air", description, WindField(), goal=goal)


def headwind(speed=6.0, goal_dz=0.0):
    description, goal = _uniform_goal(goal_dz, f"2. Steady {speed:g} m/s headwind.")
    return Case("headwind", description, WindField(Uniform(wx=-speed)), goal=goal)


def tailwind(speed=8.0, goal_dz=0.0):
    description, goal = _uniform_goal(goal_dz, f"3. Steady {speed:g} m/s tailwind.")
    return Case("tailwind", description, WindField(Uniform(wx=speed)), goal=goal)


def rising_uniform(wz=0.5, goal_dz=0.0):
    description, goal = _uniform_goal(goal_dz, f"Steady {wz:g} m/s rising air.")
    return Case("rising_uniform", description, WindField(Uniform(wz=wz)), goal=goal)


def sinking_uniform(wz=0.5, goal_dz=0.0):
    description, goal = _uniform_goal(goal_dz, f"Steady {wz:g} m/s sinking air.")
    return Case("sinking_uniform", description, WindField(Uniform(wz=-wz)), goal=goal)


def headwind_light():
    c = headwind(3.0)
    c.name = "headwind_light"
    return c


def tailwind_light():
    c = tailwind(4.0)
    c.name = "tailwind_light"
    return c


def rising_air(strength=3.0, x_c=750.0, width=100.0):
    return Case("rising_air", f"4. Rising air up to {strength:g} m/s around x = {x_c:g} m.",
                WindField(Bump(x_c, width, strength)))


def sinking_air(strength=3.0, x_c=750.0, width=100.0):
    return Case("sinking_air", f"5. Sinking air up to {strength:g} m/s around x = {x_c:g} m.",
                WindField(Bump(x_c, width, -strength)))


def goal_altitude(dz=50.0):
    return Case("goal_altitude", f"6. Still air, goal {dz:+g} m from the start altitude.", WindField(),
                goal=(ROUTE_LENGTH, Z_CRUISE + dz))


def mixed():
    """Example using every piece: headwind turning to tailwind, stronger higher up, a thermal."""
    return Case("mixed", "Example: headwind to tailwind at 900 m, shear, rising air at 500 m.",
                WindField(Uniform(wx=-5.0), RouteChange(x_c=900.0, width=80.0, delta_wx=10.0),
                          Shear(gradient=0.01), Bump(500.0, 80.0, 2.0)))


CASES = {f.__name__: f for f in [still_air, headwind, headwind_light, tailwind, tailwind_light,
                                   rising_uniform, sinking_uniform,
                                   rising_air, sinking_air, goal_altitude, mixed]}
NUMBERS = {1: "still_air", 2: "headwind", 3: "tailwind", 4: "rising_air", 5: "sinking_air",
           6: "goal_altitude"}


def get(name, **kwargs):
    """A case by name ('headwind') or SCOPE number (2). kwargs go to the case function."""
    if isinstance(name, int) or str(name).isdigit():
        name = NUMBERS[int(name)]
    return CASES[name](**kwargs)
