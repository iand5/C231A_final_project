"""
Skywalker X8 parameters and longitudinal model (vertical plane, still air).

Matches the Overleaf write-up (Sections 6-7, Table "Skywalker X8 parameters").
Sources:
  - Aerodynamics and geometry: Gryte et al., "Aerodynamic modeling of the Skywalker X8
    fixed-wing UAV", ICUAS 2018; values from x8_param.mat in https://github.com/krisgry/x8
  - Thrust model (S_p, eta_p, k_m) and pitch inertia I_yy = 0.14: Reinhardt, Gryte, Johansen,
    "Modeling of the Skywalker X8 fixed-wing UAV: flight tests and system identification", 2022,
    quoting Coates et al., "Propulsion system modeling for small fixed-wing UAVs", ICUAS 2019.
  - ETA_0 (battery, speed controller, motor and blade losses) is ASSUMED, not measured.

Angles in radians. State x = [p, h, V, gamma, theta, omega], input u = [delta_t, delta_e].
(The battery state E_b is left out here; its rate is battery_power().)
"""
import numpy as np

# ---- Environment ----
G = 9.81           # gravity [m/s^2]
RHO = 1.225        # air density, sea level [kg/m^3]

# ---- Mass, inertia, geometry ----
M = 3.364          # mass [kg]
I_YY = 0.14        # pitch moment of inertia [kg m^2] (bifilar pendulum, Reinhardt 2022;
                   # the 2018 file has 0.1702, described there as "very rough")
S = 0.75           # wing area [m^2]
C_BAR = 0.357143   # mean chord [m]

# ---- Aerodynamic coefficients (Gryte 2018) ----
CL0, CLA, CLW, CLD = 0.086736, 4.020328, 3.87, 0.278074            # lift: 0, alpha, omega_hat, delta_e
CD0, CDA, CDA2, CDD2 = 0.0197, 0.079091, 1.05547, 0.063347         # drag: 0, alpha, alpha^2, delta_e^2
CM0, CMA, CMW, CMD = 0.02275, -0.4629, -1.301237, -0.2292          # moment: 0, alpha, omega_hat, delta_e

# ---- Propulsion (Coates 2019) ----
S_P, ETA_P, K_M = 0.108, 0.248, 37.42     # prop area [m^2], prop factor [-], motor constant [m/s]
ETA_0 = 0.6                               # ASSUMED lumped efficiency [-]

# ---- Validity / limits used in the write-up ----
ALPHA_MIN, ALPHA_MAX = np.deg2rad(-10.0), np.deg2rad(12.0)   # linear-aero range (Reinhardt 2022)


def aero(V, alpha, omega, delta_e):
    """Lift, drag [N] and pitching moment [N m]  (write-up eqs. for C_L, C_D, C_m, L, D, M)."""
    qbar = 0.5 * RHO * V**2
    w_hat = C_BAR * omega / (2.0 * V)
    CL = CL0 + CLA * alpha + CLW * w_hat + CLD * delta_e
    CD = CD0 + CDA * alpha + CDA2 * alpha**2 + CDD2 * delta_e**2
    Cm = CM0 + CMA * alpha + CMW * w_hat + CMD * delta_e
    return qbar * S * CL, qbar * S * CD, qbar * S * C_BAR * Cm


def thrust(V, delta_t):
    """Thrust [N] and discharge velocity V_d [m/s]  (write-up eqs. for V_d and T)."""
    Vd = V + delta_t * (K_M - V)
    return RHO * S_P * ETA_P * Vd * (Vd - V), Vd


def battery_power(V, delta_t):
    """Battery power [W]: momentum-theory air power divided by ETA_0  (write-up eq. for P_b)."""
    T, Vd = thrust(V, delta_t)
    return T * (V + Vd) / (2.0 * ETA_0)


def f(x, u, w=(0.0, 0.0), wdot=(0.0, 0.0)):
    """Continuous dynamics dx/dt for x = [p, h, V, gamma, theta, omega], u = [delta_t, delta_e].

    w = (w_x, w_h) is the wind at the aircraft and wdot its rate along the path
    (write-up eqs. for pdot ... omegadot).
    """
    p, h, V, gam, th, om = x
    dt, de = u
    a = th - gam
    L, D, Mom = aero(V, a, om, de)
    T, _ = thrust(V, dt)
    wx, wh = w
    wdx, wdh = wdot
    return np.array([
        V * np.cos(gam) + wx,
        V * np.sin(gam) + wh,
        (T * np.cos(a) - D) / M - G * np.sin(gam) - (wdx * np.cos(gam) + wdh * np.sin(gam)),
        (T * np.sin(a) + L) / (M * V) - G * np.cos(gam) / V + (wdx * np.sin(gam) - wdh * np.cos(gam)) / V,
        om,
        Mom / I_YY,
    ])
