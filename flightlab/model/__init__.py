"""X8 point-mass model: numbers (params), equations of motion (dynamics), trim."""
from . import params
from .dynamics import (battery_power, f, lift_drag, make_rhs, make_rk4_step, mech_energy,
                       thrust)
from .trim import eta_ref, trim, trim_state
