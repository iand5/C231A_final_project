"""
Energy MPC that cannot see the wind ahead: it only knows the wind measured at the plane, now.

The forecast-using EnergyMPC predicts with the whole wind field. This one predicts with a belief
built from the single measurement (w_x, w_z) taken at the plane's position x_0 before each solve:

    w_x(x) = w_x measured                          the horizontal wind is assumed to stay
    w_z(x) = w_z measured * exp(-(x - x_0) / L_z)  rising or sinking air is assumed to fade ahead

Cost (the energy MPC's, plus a pull toward the straight start-goal line):

    J = E_used - (E_N - E_0) / eta + lambda * d_N + q_line * sum_k (z_k - z_line(x_k))^2 dt + J_smooth
    eta    = eta_ref + k_eta * (eta*(w measured) - eta*(0))     eta*: matched value, experiments.custom.eta
    lambda = lam_scale * (energy per meter of the last plan)

The five trained numbers (experiments/blind/train.py) are THETA below. With the defaults the cost is
the EnergyMPC's, so "untrained" means: the current design with the forecast taken away.

Nothing in flightlab/ is changed. MPCBase builds its model as `self.F = make_rk4_step(forecast)`;
here F is a property that returns the belief model, with the measurement as a solver parameter.
"""
import casadi as ca
import numpy as np

from flightlab.model import params as P
from flightlab.model.dynamics import battery_power, f, mech_energy
from flightlab.mpc.energy import LAMBDA_RANGE, MIN_GAIN_FOR_UPDATE, EnergyMPC
from flightlab.wind.forecast import WindField

THETA = ("eta_ref", "k_eta", "lam_scale", "log10_Lz", "q_line")
DEFAULT = dict(eta_ref=P.ETA_REF, k_eta=0.0, lam_scale=1.0, log10_Lz=4.0, q_line=0.0)
BOUNDS = dict(eta_ref=(0.36, 0.60), k_eta=(0.0, 1.5), lam_scale=(0.6, 1.6), log10_Lz=(1.3, 4.0),
              q_line=(0.0, 1.0))
ETA_RANGE = (0.35, 0.65)


def belief_step(L_z, dt=P.DT):
    """CasADi Function (s, u, p) -> s_next, p = [x_0, w_x, w_z]: one RK4 step in the believed wind."""
    s, u, p = ca.SX.sym("s", 4), ca.SX.sym("u", 2), ca.SX.sym("p", 3)

    def rhs(s):
        fade = ca.exp(-(s[0] - p[0]) / L_z)
        w = ca.vertcat(p[1], p[2] * fade)
        xdot = s[2] * ca.cos(s[3]) + w[0]
        wdot = ca.vertcat(0, -w[1] / L_z * xdot)
        return f(s, u, w, wdot)

    k1 = rhs(s)
    k2 = rhs(s + dt / 2 * k1)
    k3 = rhs(s + dt / 2 * k2)
    k4 = rhs(s + dt * k3)
    return ca.Function("f_blind", [s, u, p], [s + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)])


class BlindEnergyMPC(EnergyMPC):
    name = "blind"

    def __init__(self, forecast, goal, u_prev, eta_ref=P.ETA_REF, k_eta=0.0, lam_scale=1.0,
                 log10_Lz=4.0, q_line=0.0, **kw):
        """forecast is accepted (same call as every controller) and never used."""
        self.eta0, self.k_eta, self.lam_scale, self.q_line = eta_ref, k_eta, lam_scale, q_line
        self._Fp = belief_step(10.0 ** log10_Lz, kw.get("dt", P.DT))
        self._wind = np.zeros(3)             # [x_0, w_x, w_z] of the latest measurement
        self._built, self._line = False, None
        super().__init__(WindField(), goal, u_prev, eta_ref=eta_ref, **kw)   # empty field: unused
        self._built = True

    # ---- the model: MPCBase reads self.F; its own assignment (the forecast model) is dropped
    @property
    def F(self):
        if not self._built:                  # while the problem is being built: symbolic measurement
            if not hasattr(self, "p_wind"):
                self.p_wind = self.opti.parameter(3)
            return lambda s, u: self._Fp(s, u, self.p_wind)
        return lambda s, u: self._Fp(s, u, self._wind)

    @F.setter
    def F(self, value):
        pass

    def measure(self, t, s, w):
        """Wind at the plane, from the simulator's wind sensor, before each solve."""
        self._wind = np.array([s[0], w[0], w[1]], float)

    def _cost(self):
        S, U, N, dt, opti = self.S, self.U, self.N, self.dt, self.opti
        self.p_lam, self.p_eta, self.p_line = opti.parameter(), opti.parameter(), opti.parameter(3)
        self.E_used = sum(battery_power(S[2, k], U[0, k]) * dt for k in range(N))
        self.E_credit = (mech_energy(S[1, N], S[2, N]) - mech_energy(S[1, 0], S[2, 0])) / self.p_eta
        self.d0, self.dN = self.distance(S[0, 0], S[1, 0]), self.distance(S[0, N], S[1, N])
        x0, z0, slope = self.p_line[0], self.p_line[1], self.p_line[2]
        off = S[1, 1:] - (z0 + slope * (S[0, 1:] - x0))
        return (self.E_used - self.E_credit + self.p_lam * self.dN
                + self.q_line * dt * ca.sum2(off**2))

    def _before_solve(self, t, s):
        from experiments.custom.eta import matched_eta
        if self._line is None:
            xG, zG = self.goal
            self._line = (float(s[0]), float(s[1]), (zG - float(s[1])) / max(xG - float(s[0]), 1.0))
        _, wx, wz = self._wind
        eta = self.eta0 + self.k_eta * (float(matched_eta(wx, wz)) - float(matched_eta(0.0, 0.0)))
        self.eta_ref = float(np.clip(eta, *ETA_RANGE))
        self.opti.set_value(self.p_wind, self._wind)
        self.opti.set_value(self.p_eta, self.eta_ref)
        self.opti.set_value(self.p_line, self._line)
        super()._before_solve(t, s)

    def _after_solve(self, sol, row):
        row.update({"lambda": self._lam_used, "eta_ref": self.eta_ref, "wx_meas": self._wind[1],
                    "wz_meas": self._wind[2]})
        if sol is None:
            return
        used, credit = float(sol.value(self.E_used)), float(sol.value(self.E_credit))
        gain = float(sol.value(self.d0)) - float(sol.value(self.dN))
        if self.update_lambda and gain > MIN_GAIN_FOR_UPDATE and float(sol.value(self.dN)) > P.R_G:
            self.lam = float(np.clip(self.lam_scale * (used - credit) / gain, *LAMBDA_RANGE))
