"""
Energy-aware MPC (docs/model_and_mpc.md, "Energy-aware MPC"): minimize the battery energy for the
whole trip to the goal.

    J_E = E_used - E_credit + lambda * d_N + J_smooth

    E_used   = sum_k P_b(V_k, delta_t,k) dt                 battery spent in the window
    E_credit = (E_N - E_0) / eta_ref                        stored height and speed gained
    d_N      = distance to the goal at the end of the window
    lambda   = energy per remaining meter, updated after each solve to what the last plan achieved

Distance past the goal: the plane cannot hover, so a window that reaches past x_G must not be pushed
to stop at the goal point. Only the part of the horizontal gap still ahead counts:
    d = sqrt( gap_ahead^2 + (z - z_G)^2 ),   gap_ahead = smooth max(x_G - x, 0)
The run itself still ends when the plane is within r_G of the goal point.

Corner width d_eps [m] (option, default 1 m): how far the smooth max is rounded. Once the window reaches
past the goal, gap_ahead is nearly 0 and d is close to |z - z_G|, a V with its corner at the goal altitude;
IPOPT needs many more iterations there. A larger d_eps rounds that corner (gap_ahead at x_G is d_eps / 2).

Minimum progress: d_0 - d_N >= DD_MIN, relaxed near the end so it never asks for more than reaching
the goal (d_N <= max(d_0 - DD_MIN, r_G / 2)).
"""
import casadi as ca
import numpy as np

from ..model import params as P
from ..model.dynamics import battery_power, mech_energy
from .common import MPCBase, smooth_pos

LAMBDA_RANGE = (1.0, 30.0)     # lambda is kept in this range [J/m]
MIN_GAIN_FOR_UPDATE = 5.0      # update lambda only if the plan gains at least this much [m]


class EnergyMPC(MPCBase):
    name = "energy"

    def __init__(self, forecast, goal, u_prev, eta_ref=P.ETA_REF, lam0=P.LAMBDA_0,
                 update_lambda=True, dd_min=P.DD_MIN, d_eps=1.0, **kw):
        self.eta_ref, self.lam, self.update_lambda, self.dd_min = eta_ref, lam0, update_lambda, dd_min
        self.d_eps = d_eps
        super().__init__(forecast, goal, u_prev, **kw)

    def distance(self, x, z):
        xG, zG = self.goal
        return ca.sqrt(smooth_pos(xG - x, eps=self.d_eps)**2 + (z - zG)**2 + 1e-6)

    def _cost(self):
        S, U, N, dt = self.S, self.U, self.N, self.dt
        self.p_lam = self.opti.parameter()
        self.E_used = sum(battery_power(S[2, k], U[0, k]) * dt for k in range(N))
        self.E_credit = (mech_energy(S[1, N], S[2, N]) - mech_energy(S[1, 0], S[2, 0])) / self.eta_ref
        self.d0, self.dN = self.distance(S[0, 0], S[1, 0]), self.distance(S[0, N], S[1, N])
        return self.E_used - self.E_credit + self.p_lam * self.dN

    def _extra_constraints(self):
        self.p_dcap = self.opti.parameter()
        S, N = self.S, self.N
        self.opti.subject_to(self.distance(S[0, N], S[1, N]) <= self.p_dcap)

    def _before_solve(self, t, s):
        d0 = float(self.distance(s[0], s[1]))
        self.opti.set_value(self.p_lam, self.lam)
        self.opti.set_value(self.p_dcap, max(d0 - self.dd_min, P.R_G / 2))
        self._lam_used = self.lam

    def _after_solve(self, sol, row):
        row["lambda"] = self._lam_used
        if sol is None:
            return
        used, credit = float(sol.value(self.E_used)), float(sol.value(self.E_credit))
        gain = float(sol.value(self.d0)) - float(sol.value(self.dN))
        dN = float(sol.value(self.dN))
        row.update(E_used_plan=used, E_credit_plan=credit, gain_plan=gain)
        # Once the window reaches the goal, the plan's energy per meter no longer describes the rest
        # of the trip (it includes flying past the goal), so lambda is frozen.
        if self.update_lambda and gain > MIN_GAIN_FOR_UPDATE and dN > P.R_G:
            self.lam = float(np.clip((used - credit) / gain, *LAMBDA_RANGE))
