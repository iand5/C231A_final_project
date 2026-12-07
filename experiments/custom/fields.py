"""
The custom wind fields. Every other case has one kind of wind, so one eta_ref can be matched to it.
These change along the route, so no single eta_ref is right for the whole trip.

    front        5 m/s headwind that turns into a 6 m/s tailwind around x = 800 m
    front_lift   front, plus a 2 m/s rising column at x = 500 m (in the headwind part)
    front_late   front, plus a 2 m/s rising column at x = 1100 m (in the tailwind part)
    street       alternating rising and sinking columns (+2, -2, +2, -2 m/s at 300, 600, 900, 1200 m)
    wave         3 m/s headwind with a lee wave: vertical wind 1.5 sin(2 pi x / 500), fading with height

Same route as every case (cases.ROUTE_LENGTH, start and goal at cases.Z_CRUISE, start in trim).
`shift` moves the route features (front, columns, wave) by that many meters along the route: the
controller can be given a shifted field while the plane flies the true one (a misplaced forecast).

    from experiments.custom.fields import case
    c = case("front_lift")              # flightlab.wind.cases.Case
    c_belief = case("front_lift", shift=150.0)
"""
import casadi as ca
import numpy as np

from flightlab.wind import cases
from flightlab.wind.forecast import Bump, Custom, RouteChange, Uniform, WindField

HEAD, TAIL = 5.0, 6.0          # headwind before the front, tailwind after it [m/s]
X_FRONT, W_FRONT = 800.0, 80.0
LIFT, W_COL = 2.0, 80.0        # column strength [m/s] and width [m]
WAVE_AMP, WAVE_LEN, WAVE_DECAY, WAVE_HEAD = 1.5, 500.0, 150.0, 3.0


def _front(shift):
    return [Uniform(wx=-HEAD), RouteChange(X_FRONT + shift, W_FRONT, HEAD + TAIL)]


def _wave(shift):
    k = 2 * np.pi / WAVE_LEN
    z0 = cases.Z_CRUISE
    return Custom(lambda x, z: (0.0, WAVE_AMP * ca.sin(k * (x - shift)) * ca.exp(-(z - z0) / WAVE_DECAY)),
                  label="lee wave")


FIELDS = {
    "front": ("Headwind 5 m/s turning to tailwind 6 m/s at 800 m.",
              lambda sh: _front(sh)),
    "front_lift": ("Front at 800 m plus 2 m/s rising air at 500 m (in the headwind).",
                   lambda sh: _front(sh) + [Bump(500.0 + sh, W_COL, LIFT)]),
    "front_late": ("Front at 800 m plus 2 m/s rising air at 1100 m (in the tailwind).",
                   lambda sh: _front(sh) + [Bump(1100.0 + sh, W_COL, LIFT)]),
    "street": ("Rising and sinking columns, 2 m/s, at 300/600/900/1200 m.",
               lambda sh: [Bump(x + sh, W_COL, s * LIFT)
                           for x, s in ((300.0, 1), (600.0, -1), (900.0, 1), (1200.0, -1))]),
    "wave": ("3 m/s headwind with a lee wave (1.5 m/s, 500 m long) fading with height.",
             lambda sh: [Uniform(wx=-WAVE_HEAD), _wave(sh)]),
}
NAMES = list(FIELDS)


def field(name, shift=0.0):
    return WindField(*FIELDS[name][1](shift))


def case(name, shift=0.0):
    desc = FIELDS[name][0] + (f" Features shifted {shift:+g} m." if shift else "")
    return cases.Case(f"custom_{name}", desc, field(name, shift))
