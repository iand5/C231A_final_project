"""
The trip optimum: least battery energy any controller could use on the trip, with the whole wind known.

Adapted from Landon's `trip_optimum` (experiments/bump_study.py on landon/rising-sinking-air, PR #4) so
that this branch does not depend on that unmerged one: it takes any WindField instead of a column spec.

One open-loop problem over the whole trip (n RK4 steps of free, equal length) with the MPCs' limits,
from trim at the start to the end state of a baseline flight: R_G before the goal point, at the goal
altitude, level, at cruise speed. Start and end store the same energy, so battery and fair energy are
the same number. No actuator lag and no forecast error: a lower bound for the model, not a controller.
"""
import casadi as ca
import numpy as np

from flightlab.model import params as P, trim_state
from flightlab.model.dynamics import battery_power, make_rhs, mech_energy
from flightlab.mpc.common import IPOPT_OPTIONS, R_SMOOTH, V_BACKOFF, smooth_pos


def trip_optimum(field, goal, z0=100.0, n=240, max_cpu=300.0):
    """dict with t, s (n+1, 4), u (n, 2), P_b, E_b (battery energy [J]), ok."""
    xG, zG = goal
    s0, u0 = trim_state(P.V_C, z0, 0.0)
    rhs, z4 = make_rhs(field), ca.DM.zeros(4)
    opti = ca.Opti()
    S, U, h = opti.variable(4, n + 1), opti.variable(2, n), opti.variable()

    def step(s, u):
        k1 = rhs(s, u, z4, z4)[0]
        k2 = rhs(s + h / 2 * k1, u, z4, z4)[0]
        k3 = rhs(s + h / 2 * k2, u, z4, z4)[0]
        k4 = rhs(s + h * k3, u, z4, z4)[0]
        return s + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)

    E = 0
    opti.subject_to(S[:, 0] == s0)
    for k in range(n):
        opti.subject_to(S[:, k + 1] == step(S[:, k], U[:, k]))
        E += 0.5 * h * (battery_power(S[2, k], U[0, k]) + battery_power(S[2, k + 1], U[0, k]))
    opti.subject_to(opti.bounded(0.2, h, 1.5))
    opti.subject_to(opti.bounded(P.DT_MIN, U[0, :], P.DT_MAX))
    opti.subject_to(opti.bounded(P.ALPHA_MIN, U[1, :], P.ALPHA_MAX))
    dU = ca.horzcat(U[:, 0] - u0, U[:, 1:] - U[:, :-1])
    for i in range(2):
        opti.subject_to(opti.bounded(-P.DU_MAX[i], dU[i, :] * (P.DT / h), P.DU_MAX[i]))
    x, z, V, gam = S[0, 1:], S[1, 1:], S[2, 1:], S[3, 1:]
    cone = P.R_G / 2 + P.CONE_SLOPE * smooth_pos(xG - x)
    opti.subject_to(opti.bounded(P.V_MIN + V_BACKOFF, V, P.V_MAX))
    opti.subject_to(opti.bounded(P.Z_MIN, z, P.Z_MAX))
    opti.subject_to(opti.bounded(-P.GAMMA_MAX, gam, P.GAMMA_MAX))
    opti.subject_to(opti.bounded(-cone, z - zG, cone))
    opti.subject_to(S[:, n] == ca.vertcat(xG - P.R_G, zG, P.V_C, 0.0))
    # light smoothing against chatter; not part of the energy reported
    opti.minimize(E + 0.02 * ca.sum2(R_SMOOTH[0] * dU[0, :]**2 + R_SMOOTH[1] * dU[1, :]**2))

    xs = np.linspace(0.0, xG - P.R_G, n + 1)
    opti.set_initial(S, np.vstack([xs, z0 + (zG - z0) * xs / xs[-1], np.full(n + 1, P.V_C),
                                   np.zeros(n + 1)]))
    opti.set_initial(U, np.tile(u0[:, None], (1, n)))
    opti.set_initial(h, (xG - P.R_G) / P.V_C / n)
    opti.solver("ipopt", dict(IPOPT_OPTIONS, **{"ipopt.max_iter": 1000, "ipopt.max_cpu_time": max_cpu,
                                                "ipopt.tol": 1e-7}))
    sol = opti.solve_limited()
    ok = bool(opti.stats().get("success"))
    Sv, Uv, hv = np.array(sol.value(S)), np.array(sol.value(U)), float(sol.value(h))
    Pb = np.array([float(battery_power(Sv[2, k], Uv[0, k])) for k in range(n)])
    dE = float(mech_energy(Sv[1, -1], Sv[2, -1]) - mech_energy(Sv[1, 0], Sv[2, 0]))
    return {"t": hv * np.arange(n + 1), "s": Sv.T, "u": Uv.T, "P_b": Pb, "E_b": float(sol.value(E)),
            "stored": dE, "ok": ok}
