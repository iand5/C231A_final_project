"""
Energy MPC with a ratio cost: energy per meter of progress in the window, no rest-of-trip term
and no input-smoothing term.

    J_R = (E_used - E_credit) / max(d_0 - d_N, GAIN_FLOOR)

    E_used, E_credit   as in the energy MPC (E_credit = stored energy gained / eta_ref)
    d_0 - d_N          progress toward the goal in the 10 s window [m]
    GAIN_FLOOR         keeps the ratio finite in the last windows, where little progress is left

lambda * d_N is gone, so lambda is no longer used in the cost (it is still logged). eta_ref follows
the schedule of ScheduledEnergyMPC (use schedule="flight" for one value per flight).
Nothing in flightlab/ is changed.
"""
import casadi as ca
import numpy as np

from flightlab.model.dynamics import battery_power, mech_energy
from experiments.custom.eta import ScheduledEnergyMPC

GAIN_FLOOR = 5.0    # [m]


class RatioEnergyMPC(ScheduledEnergyMPC):
    name = "energy_ratio"

    def __init__(self, *a, **kw):
        kw.setdefault("R", np.zeros(2))          # J_smooth off
        super().__init__(*a, **kw)

    def _cost(self):
        S, U, N, dt = self.S, self.U, self.N, self.dt
        self.p_lam, self.p_eta = self.opti.parameter(), self.opti.parameter()   # p_lam set but unused
        self.E_used = sum(battery_power(S[2, k], U[0, k]) * dt for k in range(N))
        self.E_credit = (mech_energy(S[1, N], S[2, N]) - mech_energy(S[1, 0], S[2, 0])) / self.p_eta
        self.d0, self.dN = self.distance(S[0, 0], S[1, 0]), self.distance(S[0, N], S[1, N])
        gain = ca.fmax(self.d0 - self.dN, GAIN_FLOOR)
        return (self.E_used - self.E_credit) / gain
