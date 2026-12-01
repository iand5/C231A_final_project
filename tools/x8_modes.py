"""
Speed/flight-path mode (phugoid) of the point-mass X8 model at trim, and whether an RK4 step of size
dt is stable for it.

RK4 applied to dx/dt = lambda x multiplies x by R(z) = 1 + z + z^2/2 + z^3/6 + z^4/24 each step,
with z = lambda*dt. The step is stable for that mode when |R(z)| <= 1.

Run:  python tools/x8_modes.py
"""
import numpy as np

from energy_mpc.model import trim
from energy_mpc.model.dynamics import f_np


def linearize(V):
    """A matrix of the [V, gamma] dynamics at trim (finite differences)."""
    a, dt = trim(V)
    x0, u0 = np.array([0.0, 100.0, V, 0.0]), np.array([dt, a])
    idx = [2, 3]
    A = np.zeros((2, 2))
    for j, i in enumerate(idx):
        e = np.zeros(4)
        e[i] = 1e-6
        A[:, j] = ((f_np(x0 + e, u0) - f_np(x0 - e, u0)) / 2e-6)[idx]
    return A


def rk4_gain(z):
    return abs(1 + z + z**2 / 2 + z**3 / 6 + z**4 / 24)


def main():
    for V in [12.35, 18.0, 25.0]:
        lam = np.linalg.eigvals(linearize(V))
        l = lam[0]
        print(f"\nV = {V} m/s: phugoid lambda = {l.real:.3f} +/- {abs(l.imag):.3f}j, "
              f"|lambda| = {abs(l):.2f} 1/s, period = {2 * np.pi / abs(l.imag):.1f} s")
        for dt in [0.1, 0.25, 0.5, 1.0]:
            worst = max(rk4_gain(x * dt) for x in lam)
            print(f"    RK4 dt = {dt:4.2f} s: |R| = {worst:.4f}  ({'stable' if worst <= 1 else 'UNSTABLE'})")


if __name__ == "__main__":
    main()
