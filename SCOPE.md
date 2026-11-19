# Project scope: energy-aware MPC for a small fixed-wing plane in wind

ME C231A / EE C220B final project. Draft scope, for the team to edit.

## 1. Question

Does an MPC that minimizes battery energy fly differently, and use less energy, than a
standard tracking MPC, when the plane flies through known wind?

## 2. What is in and out

| In scope | Out of scope |
|---|---|
| 2D flight in the vertical plane (forward distance and altitude) | Turning, 3D flight, attitude (pitch/roll) dynamics |
| Point-mass plane model | Full 6-DOF model, PX4, hardware |
| Known wind field, given to the controller | Estimating the wind in flight |
| Simulation in Python (CasADi + IPOPT, plus a QP solver) | Real-time guarantees on embedded hardware |
| Baseline tracking MPC vs. energy MPC | Learning-based or differentiable MPC |

## 3. Model

Point-mass plane in the vertical plane, with wind.

States: x = (p, h, V, gamma)

- p: horizontal position (m)
- h: altitude (m)
- V: airspeed (m/s)
- gamma: flight-path angle, the climb angle relative to the air (rad)

Inputs: u = (T, C_L)

- T: thrust (N)
- C_L: lift coefficient (unitless), a stand-in for pitch

Wind: w = (w_x(p, h), w_h(p, h)), horizontal wind (positive = tailwind) and vertical wind
(positive = rising air).

Dynamics:

    p'     = V cos(gamma) + w_x
    h'     = V sin(gamma) + w_h
    V'     = (T - D) / m - g sin(gamma)
    gamma' = (L - m g cos(gamma)) / (m V)

    L = 0.5 rho V^2 S C_L
    D = 0.5 rho V^2 S (C_D0 + K C_L^2)

m: mass, g: gravity, rho: air density, S: wing area, C_D0: drag at zero lift,
K: induced-drag factor.

Simplification: the V' and gamma' equations ignore how the wind changes along the
path (wind-gradient terms). That is fine for steady wind zones with smooth edges. If
time allows, add those terms back.

Discretize with RK4 (4th-order Runge-Kutta) at a fixed step dt.

Plane parameters: take them from the PX4 `advanced_plane` model used in the capstone,
so numbers carry over. Until then, use a generic small UAV (m about 2 kg, S about 0.5 m^2).
**TBD: fill in the table in `params/` once checked.**

## 4. Controllers

Both use the same model, horizon N, step dt, and constraints. Only the cost changes.

### 4a. Baseline: tracking MPC

Holds a reference altitude h_ref and airspeed V_ref (the plane's best-range speed in
still air):

    J = sum_k [ q_h (h_k - h_ref)^2 + q_V (V_k - V_ref)^2 + r_T T_k^2 + r_C dC_L_k^2 ]
        + terminal cost of the same form

### 4b. Energy MPC

Pays for battery energy, plus a cost of time so the plane still makes progress:

    J = sum_k [ T_k V_k / eta * dt  +  c_t * dt ]  +  p(x_N)

    p(x_N) = (E_ref - E_N) / eta,   E = m g h + 0.5 m V^2

- eta: motor and propeller efficiency (start at 0.5, as on the capstone board)
- c_t: cost of time in J/s, the knob that trades energy against arrival time
- p(x_N): charges for any height or speed lost by the end of the horizon, so the plane
  cannot save energy by diving. Without it, the controller dives and climbs over and over.

All terms are in joules, so each weight has a physical meaning.

Open choice for the team: cost of time c_t vs. a hard progress constraint
(p_N >= p_0 + d_min). Pick one in week 1.

### 4c. Optional extra: linearized MPC

Linearize the model about steady level flight, solve the energy problem as a QP
(quadratic program; the energy term needs a quadratic approximation), and compare solve
time and energy used against the nonlinear version.

## 5. Constraints

| Constraint | Why |
|---|---|
| V_stall * 1.2 <= V <= V_max | Stall margin and structural limit |
| 0 <= T <= T_max | Motor limit; no reverse thrust |
| C_L_min <= C_L <= C_L_max | Stays in the linear lift range |
| abs(dC_L) <= rate limit per step | Stands in for pitch dynamics the point mass leaves out |
| abs(gamma) <= gamma_max | Reasonable climb and dive angles |
| h >= h_min | Ground clearance |

Soft constraints (slack with a heavy penalty) on h and V, so the problem stays feasible
in strong wind. Recursive feasibility and the terminal set are discussed in the report,
with a terminal set chosen around steady level flight.

## 6. Test cases

Route: fly from p = 0 to p = 5 km (TBD) starting at h_ref, V_ref.

1. Still air (sanity check: both controllers should cruise near best-range speed)
2. Steady headwind
3. Steady tailwind
4. Rising-air zone (a smooth bump in w_h over part of the route)
5. Sinking-air zone
6. Optional: model mismatch (controller wind is wrong by some amount)

Exact check for case 1: the steady-level-flight energy per meter has a closed form
from the drag polar, so the simulation should match it.

## 7. What we measure

- Battery energy used over the route (J)
- Flight time (s)
- Constraint violations (should be zero; report slack use)
- MPC solve time per step (mean and worst case)
- Plots: altitude, airspeed, thrust over distance, for each controller and wind case

Expected behavior (to check against): the energy MPC flies faster into a headwind,
slower with a tailwind, and slows down or climbs in rising air (speed-to-fly / MacCready
theory).

## 8. Milestones

| Date | Milestone |
|---|---|
| 11/22 | 1-page overview submitted, with each member's learning goals |
| 11/26 | Model + simulator working, still-air check passes |
| 12/1 | Baseline MPC working on all wind cases |
| 12/6 | Energy MPC working, first comparison plots |
| 12/10 | Optional extras done or dropped; results frozen |
| 12/15 | Report (3-5 pages) and 5-min video submitted; peer evals done |

## 9. Roles (to fill in)

| Area | Owner |
|---|---|
| Model, parameters, wind field, simulator | |
| Baseline tracking MPC | |
| Energy MPC | |
| Linearized QP MPC (optional) | |
| Comparisons, plots, metrics | |
| Report and video editing | |

## 10. Prior work to cite

- Stastny and Siegwart 2018, NMPC guidance for fixed-wing UAVs
- Hirst, Reale and Frew 2025, 3D path-following NMPC for fixed-wing small UAS
- Reinhardt, Gros and Johansen 2023, fixed-wing NMPC on the lowest level
- Morando et al. 2026, wind-aware optimal trajectory planning for gliding
- MacCready speed-to-fly theory
- Course notes (Borrelli, Bemporad, Morari) for MPC formulation and feasibility
