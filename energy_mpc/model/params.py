"""
Skywalker X8 numbers and the initial limits from docs/model_and_mpc.md ("Numbers").

Sources:
  - Aerodynamics and geometry: Gryte et al., ICUAS 2018; values from x8_param.mat in
    https://github.com/krisgry/x8 (elevator and pitch-rate terms are dropped in this model).
  - Thrust model (S_P, ETA_P, K_M): Coates et al., ICUAS 2019, as quoted in Reinhardt, Gryte,
    Johansen 2022. Valid angle-of-attack range [-10, 12] deg: Reinhardt et al. 2022.
  - ETA_0 (battery, speed controller, motor and blade losses) is ASSUMED, not measured.
Angles in radians, everything else SI.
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

# ---- Input limits ----
ALPHA_MIN, ALPHA_MAX = np.deg2rad(-10.0), np.deg2rad(12.0)   # linear-aero range (Reinhardt 2022)
DT_MIN, DT_MAX = 0.0, 1.0                                     # throttle range
DU_MAX = np.array([0.5, np.deg2rad(10.0)])                    # max change per MPC step [-, rad]

# ---- State limits ----
V_MIN, V_MAX = 10.6, 28.0          # airspeed [m/s]; V_MIN = 1.2 x 1-g speed at ALPHA_MAX
Z_MIN, Z_MAX = 20.0, 300.0         # altitude [m]
GAMMA_MAX = np.deg2rad(30.0)       # flight-path angle [rad]

# ---- Actuator lag in the simulated plane (ASSUMED; the MPC model has none) ----
TAU_T = 0.2        # throttle (motor and speed controller) time constant [s]
TAU_ALPHA = 0.3    # angle of attack (pitch response through the autopilot) time constant [s]

# ---- MPC ----
DT = 0.5           # MPC step [s]
N = 20             # horizon [steps]
DD_MIN = 25.0      # minimum progress toward the goal per horizon [m] (energy MPC)
R_G = 20.0         # goal radius: the run stops within this distance of the goal [m]
CONE_SLOPE = 0.1   # goal cone: |z - z_G| <= R_G/2 + CONE_SLOPE * (x_G - x), both MPCs [-]

# ---- Still-air cruise numbers (tools/x8_trim.py) ----
V_C = 12.35        # best-range airspeed [m/s]
LAMBDA_0 = 5.11    # best-range energy per meter [J/m]; first value of lambda
ETA_REF = 0.45     # exchange rate battery J -> stored J at cruise

# ---- Vertical-speed limits in still air (for sizing wind; computed 2026-12-01) ----
MIN_SINK = 0.83    # slowest sink with the motor off (glide at 10.6 m/s) [m/s]
MAX_CLIMB = 11.5   # fastest climb at full throttle (at 15.8 m/s) [m/s]
