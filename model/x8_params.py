"""
Skywalker X8 parameters and the simplified point-mass model used in docs/model_and_mpc.md.

Model (vertical plane, no pitch dynamics; wind may vary in space and time):
    state s = [x, z, V, gamma]      input u = [delta_t, alpha]
Angle of attack alpha is an input (the pitch loop is assumed fast); throttle delta_t in [0, 1].

Sources:
  - Aerodynamics and geometry: Gryte et al., ICUAS 2018; values from x8_param.mat in
    https://github.com/krisgry/x8 (elevator and pitch-rate terms are dropped in this model).
  - Thrust model (S_p, eta_p, k_m): Coates et al., ICUAS 2019, as quoted in Reinhardt, Gryte,
    Johansen 2022. Valid angle-of-attack range [-10, 12] deg: Reinhardt et al. 2022.
  - ETA_0 (battery, speed controller, motor and blade losses) is ASSUMED, not measured.
Angles in radians.
"""
import numpy as np

# ---- Environment ----
G = 9.81           # gravity [m/s^2]
RHO = 1.225        # air density, sea level [kg/m^3]

# ---- Mass and geometry ----
M = 3.364          # mass [kg]
S = 0.75           # wing area [m^2]

# ---- Aerodynamic coefficients (Gryte 2018) ----
CL0, CLA = 0.086736, 4.020328                  # lift: at alpha = 0, slope
CD0, CDA, CDA2 = 0.0197, 0.079091, 1.05547      # drag: at alpha = 0, alpha, alpha^2

# ---- Propulsion (Coates 2019) ----
S_P, ETA_P, K_M = 0.108, 0.248, 37.42     # prop area [m^2], prop factor [-], motor constant [m/s]
ETA_0 = 0.6                               # ASSUMED lumped efficiency [-]

# ---- Limits ----
ALPHA_MIN, ALPHA_MAX = np.deg2rad(-10.0), np.deg2rad(12.0)   # linear-aero range (Reinhardt 2022)


def lift_drag(V, alpha):
    """Lift and drag [N]."""
    qbar = 0.5 * RHO * V**2
    return qbar * S * (CL0 + CLA * alpha), qbar * S * (CD0 + CDA * alpha + CDA2 * alpha**2)


def thrust(V, delta_t):
    """Thrust [N] and discharge velocity V_d [m/s]."""
    Vd = V + delta_t * (K_M - V)
    return RHO * S_P * ETA_P * Vd * (Vd - V), Vd


def battery_power(V, delta_t):
    """Battery power [W]: momentum-theory air power divided by ETA_0."""
    T, Vd = thrust(V, delta_t)
    return T * (V + Vd) / (2.0 * ETA_0)


def f(s, u, w=(0.0, 0.0), wdot=(0.0, 0.0)):
    """ds/dt for state s = [x, z, V, gamma], input u = [delta_t, alpha].

    w = (w_x, w_z): wind at the aircraft. wdot = (dw_x/dt, dw_z/dt): rate of change of the wind the
    aircraft feels (from the field changing in time and from moving through it); zero for steady,
    uniform wind. a_wV and a_wg are its components along and across the flight path.
    """
    x, z, V, gam = s
    dt, a = u
    L, D = lift_drag(V, a)
    T, _ = thrust(V, dt)
    wx, wz = w
    a_wV = wdot[0] * np.cos(gam) + wdot[1] * np.sin(gam)
    a_wg = -wdot[0] * np.sin(gam) + wdot[1] * np.cos(gam)
    return np.array([
        V * np.cos(gam) + wx,
        V * np.sin(gam) + wz,
        (T * np.cos(a) - D) / M - G * np.sin(gam) - a_wV,
        (T * np.sin(a) + L) / (M * V) - G * np.cos(gam) / V - a_wg / V,
    ])
