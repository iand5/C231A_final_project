"""
Steady level flight (trim) of the Skywalker X8 in still air with the point-mass model, and the cruise
numbers in docs/model_and_mpc.md: best-range speed V_c, best-endurance speed, eta_ref.

Run:  python x8_trim.py
"""
import numpy as np
from scipy.optimize import fsolve

import x8_params as X


def trim(V):
    """Solve Vdot = gammadot = 0 with gamma = 0. Returns alpha, delta_t."""
    def eqs(z):
        a, dt = z
        r = X.f([0.0, 100.0, V, 0.0], [dt, a])
        return [r[2], r[3]]
    a, dt = fsolve(eqs, [0.05, 0.2])
    return a, dt


def eta_ref(V, dt, h=1e-6):
    """Marginal efficiency d(TV)/dP_b at fixed V, varying throttle."""
    T1, _ = X.thrust(V, dt)
    T2, _ = X.thrust(V, dt + h)
    return (T2 - T1) * V / (X.battery_power(V, dt + h) - X.battery_power(V, dt))


def main():
    CLmax = X.CL0 + X.CLA * X.ALPHA_MAX
    v1g = np.sqrt(2 * X.M * X.G / (X.RHO * X.S * CLmax))
    print(f"1-g speed at alpha_max = 12 deg: {v1g:.2f} m/s  ->  V_min = 1.2x = {1.2 * v1g:.1f} m/s")

    Vs = np.linspace(10.6, 28, 349)
    Pbs = np.array([X.battery_power(V, trim(V)[1]) for V in Vs])
    i_r, i_e = int(np.argmin(Pbs / Vs)), int(np.argmin(Pbs))
    V_c, V_e = Vs[i_r], Vs[i_e]

    print("\n  V[m/s]  alpha[deg]  throttle   T[N]   P_b[W]   P_b/V[J/m]")
    for V in [round(V_e, 1), round(V_c, 1), 18.0, 22.0]:
        a, dt = trim(V)
        T, _ = X.thrust(V, dt)
        Pb = X.battery_power(V, dt)
        print(f"  {V:6.1f}  {np.rad2deg(a):9.2f}  {dt:8.3f}  {T:6.2f}  {Pb:7.1f}  {Pb / V:9.2f}")

    a, dt = trim(V_c)
    print(f"\nbest range (min P_b/V):   V_c = {V_c:.2f} m/s, {Pbs[i_r] / V_c:.2f} J/m, "
          f"eta_ref = {eta_ref(V_c, dt):.3f}")
    print(f"best endurance (min P_b): {V_e:.2f} m/s, {Pbs[i_e]:.1f} W")


if __name__ == "__main__":
    main()
