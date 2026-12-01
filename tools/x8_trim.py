"""
Cruise numbers in docs/model_and_mpc.md: best-range speed V_c, best-endurance speed, eta_ref.

Run:  python tools/x8_trim.py
"""
import numpy as np

from energy_mpc.model import eta_ref, params as P, trim
from energy_mpc.model.dynamics import battery_power_np, thrust_np


def main():
    CLmax = P.CL0 + P.CLA * P.ALPHA_MAX
    v1g = np.sqrt(2 * P.M * P.G / (P.RHO * P.S * CLmax))
    print(f"1-g speed at alpha_max = 12 deg: {v1g:.2f} m/s  ->  V_min = 1.2x = {1.2 * v1g:.1f} m/s")

    Vs = np.linspace(10.6, 28, 349)
    Pbs = np.array([battery_power_np(V, trim(V)[1]) for V in Vs])
    i_r, i_e = int(np.argmin(Pbs / Vs)), int(np.argmin(Pbs))
    V_c, V_e = Vs[i_r], Vs[i_e]

    print("\n  V[m/s]  alpha[deg]  throttle   T[N]   P_b[W]   P_b/V[J/m]")
    for V in [round(V_e, 1), round(V_c, 1), 18.0, 22.0]:
        a, dt = trim(V)
        T, _ = thrust_np(V, dt)
        Pb = battery_power_np(V, dt)
        print(f"  {V:6.1f}  {np.rad2deg(a):9.2f}  {dt:8.3f}  {T:6.2f}  {Pb:7.1f}  {Pb / V:9.2f}")

    a, dt = trim(V_c)
    print(f"\nbest range (min P_b/V):   V_c = {V_c:.2f} m/s, {Pbs[i_r] / V_c:.2f} J/m, "
          f"eta_ref = {eta_ref(V_c, dt):.3f}")
    print(f"best endurance (min P_b): {V_e:.2f} m/s, {Pbs[i_e]:.1f} W")


if __name__ == "__main__":
    main()
