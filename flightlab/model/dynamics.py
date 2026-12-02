"""
Point-mass X8 model in the vertical plane, written once in CasADi (docs/model_and_mpc.md, sections 1-4).

    state s = [x, z, V, gamma]      input u = [delta_t, alpha]

The functions below take CasADi symbols (for the MPC) or numbers. Numeric wrappers ending in `_np`
return NumPy values for scripts and tests.

Wind enters through w = (w_x, w_z) and its rate wdot as felt by the plane:
    w    = (1 + eps) * w_f(x, z) + e
    wdot = (1 + eps) * J_wf @ [xdot, zdot] + epsdot * w_f + edot
where w_f is the forecast, J_wf its Jacobian, and q = [eps_x, eps_z, e_x, e_z] the forecast errors.
The controller predicts with q = 0 (forecast only).
"""
import casadi as ca
import numpy as np

from . import params as P


# ------------------------------------------------------------------ forces and power
def lift_drag(V, alpha):
    """Lift and drag [N]."""
    qbar = 0.5 * P.RHO * V**2
    return (qbar * P.S * (P.CL0 + P.CLA * alpha),
            qbar * P.S * (P.CD0 + P.CDA * alpha + P.CDA2 * alpha**2))


def thrust(V, delta_t):
    """Thrust [N] and propeller discharge velocity V_d [m/s] (Coates 2019)."""
    Vd = V + delta_t * (P.K_M - V)
    return P.RHO * P.S_P * P.ETA_P * Vd * (Vd - V), Vd


def battery_power(V, delta_t):
    """Battery power [W]: momentum-theory air power T(V + V_d)/2 divided by ETA_0."""
    T, Vd = thrust(V, delta_t)
    return T * (V + Vd) / (2.0 * P.ETA_0)


def mech_energy(z, V):
    """Mechanical energy E = 1/2 m V^2 + m g z [J]."""
    return 0.5 * P.M * V**2 + P.M * P.G * z


# ------------------------------------------------------------------ equations of motion
def f(s, u, w, wdot):
    """ds/dt. s = [x, z, V, gamma], u = [delta_t, alpha], w = [w_x, w_z], wdot = d(w)/dt felt."""
    gam, V = s[3], s[2]
    dt, a = u[0], u[1]
    L, D = lift_drag(V, a)
    T, _ = thrust(V, dt)
    a_wV = wdot[0] * ca.cos(gam) + wdot[1] * ca.sin(gam)       # along the flight path
    a_wg = -wdot[0] * ca.sin(gam) + wdot[1] * ca.cos(gam)      # across it
    return ca.vertcat(
        V * ca.cos(gam) + w[0],
        V * ca.sin(gam) + w[1],
        (T * ca.cos(a) - D) / P.M - P.G * ca.sin(gam) - a_wV,
        (T * ca.sin(a) + L) / (P.M * V) - P.G * ca.cos(gam) / V - a_wg / V,
    )


def make_rhs(field, name="rhs"):
    """CasADi Function (s, u, q, qdot) -> (sdot, P_b, w, wdot) for a forecast wind field.

    q = [eps_x, eps_z, e_x, e_z] are the forecast errors and qdot their rates. Pass zeros for the
    controller's forecast-only prediction.
    """
    s, u = ca.SX.sym("s", 4), ca.SX.sym("u", 2)
    q, qd = ca.SX.sym("q", 4), ca.SX.sym("qdot", 4)
    x, z, V, gam = s[0], s[1], s[2], s[3]
    wf = field.expr(x, z)
    J = ca.jacobian(wf, ca.vertcat(x, z))
    w = (1 + q[0:2]) * wf + q[2:4]
    posdot = ca.vertcat(V * ca.cos(gam), V * ca.sin(gam)) + w
    wdot = (1 + q[0:2]) * ca.mtimes(J, posdot) + qd[0:2] * wf + qd[2:4]
    return ca.Function(name, [s, u, q, qd], [f(s, u, w, wdot), battery_power(V, u[0]), w, wdot],
                       ["s", "u", "q", "qdot"], ["sdot", "P_b", "w", "wdot"])


def make_rk4_step(field, dt=P.DT, name="f_d"):
    """CasADi Function (s, u) -> s_next: one RK4 step of the forecast-only model (what the MPC uses)."""
    rhs = make_rhs(field)
    s, u = ca.SX.sym("s", 4), ca.SX.sym("u", 2)
    z4 = ca.DM.zeros(4)
    k1 = rhs(s, u, z4, z4)[0]
    k2 = rhs(s + dt / 2 * k1, u, z4, z4)[0]
    k3 = rhs(s + dt / 2 * k2, u, z4, z4)[0]
    k4 = rhs(s + dt * k3, u, z4, z4)[0]
    return ca.Function(name, [s, u], [s + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)], ["s", "u"], ["s_next"])


# ------------------------------------------------------------------ numeric wrappers
_s, _u, _w, _wd = ca.SX.sym("s", 4), ca.SX.sym("u", 2), ca.SX.sym("w", 2), ca.SX.sym("wdot", 2)
_V, _d = ca.SX.sym("V"), ca.SX.sym("delta_t")
_F = ca.Function("f", [_s, _u, _w, _wd], [f(_s, _u, _w, _wd)])
_PB = ca.Function("P_b", [_V, _d], [battery_power(_V, _d)])
_T = ca.Function("T", [_V, _d], list(thrust(_V, _d)))


def f_np(s, u, w=(0.0, 0.0), wdot=(0.0, 0.0)):
    """ds/dt as a NumPy array."""
    return np.array(_F(s, u, w, wdot)).ravel()


def battery_power_np(V, delta_t):
    return float(_PB(V, delta_t))


def thrust_np(V, delta_t):
    """(T, V_d) as floats."""
    T, Vd = _T(V, delta_t)
    return float(T), float(Vd)
