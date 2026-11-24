"""
Steady level flight (trim) of the Skywalker X8 in still air, and the cruise numbers used in the
write-up (Section 7, "Cruise check" box): best-range speed V_c, min-power speed, eta_ref.

Run:  python x8_trim.py
"""
import numpy as np
from scipy.optimize import fsolve

import x8_params as X


def trim(V):
    """Solve Vdot = gammadot = omegadot = 0 with gamma = 0. Returns alpha, delta_e, delta_t."""
    def eqs(z):
        a, de, dt = z
        r = X.f([0.0, 100.0, V, 0.0, a, 0.0], [dt, de])
        return [r[2], r[3], r[5]]
    a, de, dt = fsolve(eqs, [0.05, 0.0, 0.2])
    return a, de, dt


def eta_ref(V, dt, h=1e-6):
    """Marginal efficiency d(TV)/dP_b at fixed V, varying throttle (write-up eq. for eta_ref)."""
    T1, _ = X.thrust(V, dt)
    T2, _ = X.thrust(V, dt + h)
    return (T2 - T1) * V / (X.battery_power(V, dt + h) - X.battery_power(V, dt))


def main():
    CLmax = X.CL0 + X.CLA * X.ALPHA_MAX
    v1g = np.sqrt(2 * X.M * X.G / (X.RHO * X.S * CLmax))
    print(f"1-g speed at alpha_max = 12 deg: {v1g:.2f} m/s  ->  V_min = 1.2x = {1.2 * v1g:.1f} m/s")

    print("\n  V[m/s]  alpha[deg]  de[deg]  throttle   T[N]   P_b[W]   eta   eta_marg  P_b/V[J/m]")
    for V in [11.15, 12, 13.55, 16, 18, 20, 22, 25]:
        a, de, dt = trim(V)
        T, _ = X.thrust(V, dt)
        Pb = X.battery_power(V, dt)
        print(f"  {V:6.2f}  {np.rad2deg(a):9.2f}  {np.rad2deg(de):7.2f}  {dt:8.3f}  {T:6.2f}  {Pb:7.1f}"
              f"  {T * V / Pb:5.3f}  {eta_ref(V, dt):8.3f}  {Pb / V:9.2f}")

    Vs = np.linspace(11, 28, 341)
    Pbs = np.array([X.battery_power(V, trim(V)[2]) for V in Vs])
    i_r, i_e = int(np.argmin(Pbs / Vs)), int(np.argmin(Pbs))
    a, de, dt = trim(Vs[i_r])
    print(f"\nbest range (min P_b/V):  V_c = {Vs[i_r]:.2f} m/s, {Pbs[i_r] / Vs[i_r]:.2f} J/m, "
          f"eta_ref = {eta_ref(Vs[i_r], dt):.3f}")
    print(f"best endurance (min P_b): {Vs[i_e]:.2f} m/s, {Pbs[i_e]:.1f} W")


if __name__ == "__main__":
    main()
