"""
Flights for tuning the energy MPC, and a separate test set the tuner never sees.

A flight id is "case|dz|seed" or "case|dz|seed|L":
    case   a case name: any name experiments.main_pair accepts (still_air, rising_air, shear_head6,
           custom_street, mixed, ...), a thermal variant (thermal_s1.5 = 1.5 m/s, thermal_x300 = at
           x = 300 m), or a random wind rand_<k>
    dz     goal altitude relative to the start [m], e.g. +50
    seed   forecast-error seed, or "-" for a perfect forecast
    L      route length [m], default 1500. The wind field is stretched along x by L / 1500, so every
           feature (thermals, fronts, waves) sits at the same fraction of the route.
    Start altitude 100 m; for a goal below the start the plane starts |dz| higher and the goal is at
    100 m, so nothing comes near the 20 m floor.

TUNING  49 flights: the 1500 m flights with something to gain (vertical wind or a goal off the start
        altitude), thermal strength/position and goal-height variants, 8 flights on 750 m and
        3000 m routes with goals at slopes of about 3% and 6%, and 6 flights with forecast errors
        (seeds 11-16, not used in the test set)
TEST    69 flights: 30 random winds on random routes (600-4000 m, goal slope within +-6%, |dz| <= 120 m),
        33 tuning flights flown with forecast errors (3 seeds), and the 6 level-goal flights with no
        vertical wind (both controllers should tie there)
"""
import dataclasses

import numpy as np

from flightlab.wind import cases as fl_cases
from flightlab.wind.errors import ErrorModel
from flightlab.wind.forecast import Bump, RouteChange, Shear, Uniform, WindField

# ------------------------------------------------------------------ flight lists
_VERT = ["rising_air", "sinking_air", "custom_front_lift", "custom_front_late", "custom_street",
         "custom_wave", "mixed"]
_OFF = ["still_air", "headwind", "tailwind", "rising_air", "sinking_air", "shear_head6", "shear_tail6",
        "custom_front_lift", "custom_street", "custom_wave", "mixed"]
_EXTRA = ["thermal_s1.5|+0|-", "thermal_s4.5|+0|-", "thermal_x300|-50|-", "thermal_x1200|+50|-",
          "still_air|+100|-", "rising_air|-25|-",
          # other route lengths: goals at about 6% and 3% slope, thermals stretched with the route
          "still_air|+45|-|750", "still_air|-22|-|750", "rising_air|+0|-|750", "rising_air|-45|-|750",
          "still_air|+90|-|3000", "still_air|-180|-|3000", "rising_air|+0|-|3000",
          "thermal_x300|+90|-|3000"]
# forecast errors at the usual size, with seeds the test set doesn't use (it uses 1-3)
_ERR_TUNE = ["rising_air|+0|11", "mixed|+0|12", "custom_wave|+50|13", "still_air|-50|14",
             "sinking_air|+50|15", "thermal_x300|-50|16"]

TUNING = ([f"{c}|+0|-" for c in _VERT] + [f"{c}|+50|-" for c in _OFF] + [f"{c}|-50|-" for c in _OFF]
          + _EXTRA + _ERR_TUNE)

_ERR = ["rising_air|+0", "sinking_air|+0", "custom_street|+0", "custom_wave|+0", "mixed|+0",
        "still_air|+50", "still_air|-50", "rising_air|-50", "headwind|+50", "custom_front_lift|-50",
        "shear_head6|+50"]
_TIE = ["still_air", "headwind", "tailwind", "shear_head6", "shear_tail6", "custom_front"]
N_RANDOM = 30


# ------------------------------------------------------------------ random winds
def _rng(k):
    return np.random.default_rng(1000 + int(k))


def random_route(k):
    """(route length L [m], goal height dz [m]) for random case k: L in 600-4000 m, goal slope within
    +-6% (zero a fifth of the time), |dz| <= 120 m."""
    r = np.random.default_rng(5000 + int(k))
    L = float(np.round(r.uniform(600.0, 4000.0), -1))
    slope = 0.0 if r.random() < 0.2 else r.uniform(-0.06, 0.06)
    return int(L), int(np.clip(np.round(slope * L), -120, 120))


def random_field(k):
    """A random wind: base headwind or tailwind, maybe a change along the route, 0-2 rising or sinking
    columns, maybe wind growing with height. Horizontal wind stays within about +-7 m/s."""
    r = _rng(k)
    r.random()
    wx0 = r.uniform(-6.0, 6.0)
    pieces, desc = [Uniform(wx=wx0)], [f"base wind {wx0:+.1f} m/s"]
    if r.random() < 0.5:
        x_c, d = r.uniform(300.0, 1200.0), r.uniform(-8.0, 8.0)
        d = float(np.clip(wx0 + d, -6.0, 6.0) - wx0)
        pieces.append(RouteChange(x_c=x_c, width=r.uniform(50.0, 150.0), delta_wx=d))
        desc.append(f"changes by {d:+.1f} m/s at {x_c:.0f} m")
    for _ in range(int(r.integers(0, 3))):
        s = r.choice([-1.0, 1.0]) * r.uniform(1.0, 3.0)
        x_c, wid = r.uniform(200.0, 1300.0), r.uniform(60.0, 150.0)
        pieces.append(Bump(x_c=x_c, width=wid, strength=s))
        desc.append(f"{'rising' if s > 0 else 'sinking'} {abs(s):.1f} m/s at {x_c:.0f} m")
    if r.random() < 0.4:
        g = r.uniform(-0.02, 0.02)
        pieces.append(Shear(gradient=g))
        desc.append(f"{100 * g:+.1f} m/s per 100 m of height")
    return WindField(*pieces), "; ".join(desc)


TEST = ([f"rand_{k}|{random_route(k)[1]:+d}|-|{random_route(k)[0]}" for k in range(N_RANDOM)]
        + [f"{f}|{s}" for f in _ERR for s in (1, 2, 3)]
        + [f"{c}|+0|-" for c in _TIE])


# ------------------------------------------------------------------ building a flight
def base_case(name):
    if name.startswith("thermal_s"):
        return fl_cases.rising_air(strength=float(name[len("thermal_s"):]))
    if name.startswith("thermal_x"):
        return fl_cases.rising_air(x_c=float(name[len("thermal_x"):]))
    if name.startswith("rand_"):
        field, desc = random_field(int(name[len("rand_"):]))
        return fl_cases.Case(name, "Random wind: " + desc, field)
    from experiments.main_pair import _base_case
    return _base_case(name)


class Stretch:
    """A wind field stretched along x: w(x, z) = field(x * k, z)."""

    def __init__(self, field, k):
        self.field, self.k = field, float(k)

    def __call__(self, x, z):
        w = self.field.expr(x * self.k, z)
        return w[0], w[1]


def flight(fid):
    """(case, ErrorTrace or None) for a flight id: goal moved by dz, route stretched to L."""
    parts = fid.split("|")
    name, dz, seed = parts[:3]
    L = float(parts[3]) if len(parts) > 3 else fl_cases.ROUTE_LENGTH
    c = base_case(name)
    dz = float(dz)
    field = c.forecast if L == fl_cases.ROUTE_LENGTH else WindField(Stretch(c.forecast, fl_cases.ROUTE_LENGTH / L))
    z_start, z_goal = (c.s0[1], c.s0[1] + dz) if dz >= 0 else (c.s0[1] - dz, c.s0[1])
    s0 = np.array(c.s0, float)
    s0[1] = z_start
    desc = c.description + (f" Goal {dz:+g} m." if dz else "") + (f" Route {L:g} m." if L != fl_cases.ROUTE_LENGTH else "")
    c = dataclasses.replace(c, forecast=field, goal=(L, z_goal), s0=s0, description=desc)
    errors = None if seed == "-" else ErrorModel().sample(int(seed))
    return c, errors


SETS = {"tuning": TUNING, "test": TEST}
