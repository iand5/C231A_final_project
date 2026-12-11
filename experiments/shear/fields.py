"""
Wind that grows with altitude: a linear boundary layer, zero at the ground.

    w_x = s * g * z          s = +1 tailwind, -1 headwind;  g = gradient [1/s]

g = 0.02, 0.04, 0.06 give 2, 4, 6 m/s at the 100 m cruise altitude (and twice that at 200 m).
Names: "tail2", "tail4", "tail6", "head2", "head4", "head6" (the number is the wind at 100 m, m/s).

Same route as every case: start in trim at 100 m and 12.35 m/s, goal 1500 m ahead at 100 m.

Forecasts the controller can be given instead of the true field (the plane always flies the true one):
    "true"      the true profile
    "uniform"   the wind at 100 m everywhere: the shear is missed (a single forecast wind number)
    "half"      the gradient forecast 50% too weak
    "x1.5"      the gradient forecast 50% too strong

    from experiments.shear.fields import case
    c = case("tail4")                     # flightlab.wind.cases.Case
    belief = forecast("tail4", "uniform") # WindField
"""
from flightlab.wind import cases
from flightlab.wind.forecast import Shear, Uniform, WindField

STRENGTHS = (2.0, 4.0, 6.0)          # wind at 100 m [m/s]
Z_REF = cases.Z_CRUISE               # 100 m
NAMES = [f"{d}{int(s)}" for d in ("tail", "head") for s in STRENGTHS]
BELIEFS = ("true", "uniform", "half", "x1.5")


def parse(name):
    """(sign, wind at 100 m) for a field name, e.g. 'head4' -> (-1, 4.0)."""
    sign = 1.0 if name.startswith("tail") else -1.0
    return sign, float(name[4:])


def gradient(name):
    """Signed gradient d w_x / dz [1/s]."""
    sign, w100 = parse(name)
    return sign * w100 / Z_REF


def field(name, belief="true"):
    g = gradient(name)
    if belief == "true":
        return WindField(Shear(g, z_ref=0.0))
    if belief == "uniform":
        return WindField(Uniform(wx=g * Z_REF))
    if belief == "half":
        return WindField(Shear(0.5 * g, z_ref=0.0))
    if belief == "x1.5":
        return WindField(Shear(1.5 * g, z_ref=0.0))
    raise ValueError(f"belief must be one of {BELIEFS}")


def describe(name):
    sign, w = parse(name)
    kind = "tailwind" if sign > 0 else "headwind"
    return (f"{kind.capitalize()} growing with altitude: 0 at the ground, {w:g} m/s at 100 m, "
            f"{2 * w:g} m/s at 200 m.")


def case(name):
    return cases.Case(f"shear_{name}", describe(name), field(name))
