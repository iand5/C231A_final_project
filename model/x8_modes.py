"""
Longitudinal modes of the Skywalker X8 at trim, and whether an RK4 step of size dt is stable for them
(write-up Section 8, "Choosing the step" box).

RK4 applied to dx/dt = lambda x multiplies x by R(z) = 1 + z + z^2/2 + z^3/6 + z^4/24 each step,
with z = lambda*dt. The step is stable for that mode when |R(z)| <= 1.

Run:  python x8_modes.py
"""
import numpy as np

import x8_params as X
from x8_trim import trim


def linearize(V):
    """A matrix of the [V, gamma, theta, omega] dynamics at trim (finite differences)."""
    a, de, dt = trim(V)
    x0, u0 = np.array([0.0, 100.0, V, 0.0, a, 0.0]), np.array([dt, de])
    idx = [2, 3, 4, 5]
    A = np.zeros((4, 4))
    for j, i in enumerate(idx):
        e = np.zeros(6)
        e[i] = 1e-6
        A[:, j] = ((X.f(x0 + e, u0) - X.f(x0 - e, u0)) / 2e-6)[idx]
    return A


def rk4_gain(z):
    return abs(1 + z + z**2 / 2 + z**3 / 6 + z**4 / 24)


def main():
    for V in [13.55, 18.0, 25.0]:
        lam = np.linalg.eigvals(linearize(V))
        print(f"\nV = {V} m/s")
        for l in sorted(lam, key=abs, reverse=True)[::2]:      # one of each complex pair
            wn, zeta = abs(l), -l.real / abs(l)
            name = "short period" if abs(l) > 3 else "phugoid"
            print(f"  {name:12s} lambda = {l.real:7.3f} +/- {abs(l.imag):6.3f}j   "
                  f"|lambda| = {wn:5.2f} 1/s, damping = {zeta:.3f}, period = {2 * np.pi / abs(l.imag):5.2f} s")
        for dt in [0.05, 0.1, 0.2, 0.25]:
            worst = max(rk4_gain(l * dt) for l in lam)
            print(f"    RK4 dt = {dt:4.2f} s: max |R(lambda dt)| = {worst:.3f}  "
                  f"({'stable' if worst <= 1 else 'UNSTABLE'})")


if __name__ == "__main__":
    main()
