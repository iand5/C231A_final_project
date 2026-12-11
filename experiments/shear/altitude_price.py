"""
An altitude-aware price per remaining meter for the energy MPC (a quick test for the shear case).

The energy MPC ends its 10 s window with  lambda * d_N : every remaining meter costs the same lambda,
wherever the window ends. In wind that grows with altitude that is wrong: a meter flown low in a
headwind shear is cheaper than one flown high. The plan cannot see this, because the window (about
125 m) is too short to feel the difference, so the altitude it picks is set only by eta_ref.

Here the price depends on where the window ends:

    terminal = kappa * e*(w_x(x_N, z_N)) * d_N
    e*(w)    = battery energy per ground meter at the best speed for wind w (the speed-to-fly table,
               flightlab.model.speed_to_fly.best_energy_per_meter)
    kappa    = lambda / e*(w_x at the plane)        set before each solve

So at the plane's own altitude the price is still lambda (Dinkelbach update unchanged); ending the
window where the wind is better lowers the price of the rest of the trip in proportion. Climbing back
to the goal altitude is already charged by the stored-energy term (a lower end state is a debit).

Nothing in flightlab/ is changed.
"""
import casadi as ca
import numpy as np

from flightlab.model.dynamics import battery_power, mech_energy
from flightlab.model.speed_to_fly import WX, best_energy_per_meter
from experiments.custom.eta import ScheduledEnergyMPC


def _e_star():
    """CasADi function w_x -> e*(w_x) (no vertical wind), clipped to the table."""
    lut = ca.interpolant("e_star", "bspline", [WX], np.ravel(best_energy_per_meter(WX, 0.0 * WX)))
    w = ca.MX.sym("w")
    return ca.Function("e_star_c", [w], [lut(ca.fmax(ca.fmin(w, WX[-1]), WX[0]))])


class AltitudePriceEnergyMPC(ScheduledEnergyMPC):
    name = "energy_altitude_price"

    def _cost(self):
        S, U, N, dt = self.S, self.U, self.N, self.dt
        self.e_star = _e_star()
        self.p_lam, self.p_eta = self.opti.parameter(), self.opti.parameter()
        self.E_used = sum(battery_power(S[2, k], U[0, k]) * dt for k in range(N))
        self.E_credit = (mech_energy(S[1, N], S[2, N]) - mech_energy(S[1, 0], S[2, 0])) / self.p_eta
        self.d0, self.dN = self.distance(S[0, 0], S[1, 0]), self.distance(S[0, N], S[1, N])
        wN = self.forecast.function()(S[0, N], S[1, N])[0]
        self.price_ratio = self.e_star(wN[0])           # e* at the window's end (kappa scales it)
        self.p_kappa = self.opti.parameter()
        return self.E_used - self.E_credit + self.p_kappa * self.price_ratio * self.dN

    def _before_solve(self, t, s):
        super()._before_solve(t, s)                    # sets eta, lambda (p_lam unused here), dcap
        w0 = float(self.forecast(s[0], s[1])[0][0])
        self.opti.set_value(self.p_kappa, self.lam / float(self.e_star(w0)))
