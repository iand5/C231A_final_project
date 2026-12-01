# Energy-aware MPC for a small fixed-wing UAV in wind

ME C231A / EE C220B final project. This page is the single source for the math; edit it directly.
Code in [`model/`](../model) uses the same symbols.

## Summary (read this first)

**Question.** Can an MPC that minimizes battery energy fly a small electric plane to a goal point
through wind using less energy than a standard MPC that just holds altitude and speed?

```mermaid
flowchart LR
    W["Known wind field"] --> MPC["MPC<br/>baseline or energy-aware"]
    MPC -->|"throttle, angle of attack"| SIM["Plane simulation"]
    SIM -->|"position, altitude, speed, path angle"| MPC
    SIM --> CMP["Compare battery energy,<br/>flight time, limits"]
```

**The plane** (Skywalker X8, 3.4 kg) is a point moving in a vertical plane. Four numbers describe it:
position $p$, altitude $h$, airspeed $V$, and flight-path angle $\gamma$ (climb angle). The controller
sets the throttle $\delta_t$ and the angle of attack $\alpha$ (how steeply the wing meets the air).

```math
\dot p = V\cos\gamma + w_x \qquad
\dot h = V\sin\gamma + w_h \qquad
\dot V = \frac{T\cos\alpha - D}{m} - g\sin\gamma \qquad
\dot\gamma = \frac{T\sin\alpha + L}{mV} - \frac{g\cos\gamma}{V}
```

Wind $(w_x, w_h)$ moves the plane over the ground; thrust $T$, drag $D$, lift $L$ and gravity change its
speed and climb angle.

**The energy-aware controller** minimizes energy for the whole trip:

```math
J_E = \underbrace{E_{used}}_{\text{battery spent}} - \underbrace{E_{credit}}_{\text{height and speed gained}} + \underbrace{\lambda\, d_N}_{\text{estimated energy to finish}}
```

**What to expect.** In still air the cheapest speed is about **12.4 m/s (5.1 J per meter)**. With wind,
the energy MPC should fly faster into headwinds, use less throttle in rising air, and cross sinking air
quickly. The baseline ignores all of that.

The rest of the page defines every piece. Each equation is written in named pieces; the parts below it
define them. There are no derivations.

---

## 1. Plane model

**State and input**

```math
x = \begin{bmatrix} p & h & V & \gamma \end{bmatrix}^\top, \qquad
u = \begin{bmatrix} \delta_t & \alpha \end{bmatrix}^\top
```

| Symbol | Meaning | Units |
|---|---|---|
| $p$ | horizontal position, toward the goal | m |
| $h$ | altitude | m |
| $V$ | airspeed: speed through the air, not over the ground | m/s |
| $\gamma$ | flight-path angle: direction of motion through the air, up from horizontal | rad |
| $\delta_t$ | throttle, 0 (off) to 1 (full) | - |
| $\alpha$ | angle of attack: angle between the wing and the oncoming air | rad |

**Equations of motion** (the four in the summary), with labels:

```math
\dot V = \underbrace{\frac{T\cos\alpha - D}{m}}_{\text{thrust vs. drag}} \; \underbrace{-\, g\sin\gamma}_{\text{climbing slows the plane}}
\qquad
\dot\gamma = \underbrace{\frac{T\sin\alpha + L}{mV}}_{\text{lift bends the path up}} \; \underbrace{-\, \frac{g\cos\gamma}{V}}_{\text{gravity bends it down}}
```

**Simplifications** (chosen to keep the model small):
- No pitch dynamics: the angle of attack is set directly, as if the plane's own pitch control were
  instant. A rate limit on $\alpha$ stands in for the delay.
- Wind is any smooth field $w(p, h)$ that does not change in time. Effects of wind changing along the
  path (used in dynamic soaring) are left out; rising air still works through $w_h$.
- Flat ground; constant mass, gravity $g$ and air density $\rho$.

---

## 2. Forces

**Lift and drag**

```math
L = \bar q\, S\, C_L, \qquad D = \bar q\, S\, C_D, \qquad \bar q = \tfrac{1}{2}\rho V^2
```

$\bar q$ is the dynamic pressure (how hard the oncoming air pushes) and $S$ the wing area.

**Coefficients** (X8 model):

```math
C_L = C_{L0} + C_{L\alpha}\,\alpha, \qquad
C_D = \underbrace{C_{D0}}_{\text{friction, shape}} + \underbrace{C_{D\alpha}\,\alpha + C_{D\alpha^2}\,\alpha^2}_{\text{cost of making lift}}
```

Lift grows with $\alpha$; drag grows faster. That trade-off is why a best cruise speed exists.

**Thrust**

```math
T = \underbrace{\rho\, S_p\, \eta_p\, V_d}_{\text{air mass per second}}\; \underbrace{(V_d - V)}_{\text{speed added}},
\qquad V_d = V + \delta_t\,(k_m - V)
```

$V_d$ is the speed of the air leaving the propeller; throttle moves it from $V$ (off) toward $k_m$ (full).

---

## 3. Battery power and energy

**Battery power**

```math
P_b = \frac{P_{air}}{\eta_0}, \qquad
P_{air} = \underbrace{T V}_{\text{useful push}} + \underbrace{\tfrac{1}{2}\, T\, (V_d - V)}_{\text{lost in the propeller wash}}
```

$\eta_0 = 0.6$ lumps battery, speed-controller, motor and blade losses (**assumed**, not measured).

**Mechanical energy** (height and speed, both stored):

```math
E = E_{kinetic} + E_{potential}, \qquad E_{kinetic} = \tfrac{1}{2} m V^2, \qquad E_{potential} = m g h
```

**Energy budget** (where energy comes from and goes):

```math
\dot E = \underbrace{T V\cos\alpha}_{\text{thrust in}} - \underbrace{D V}_{\text{drag out}} + \underbrace{m g\, w_h}_{\text{rising air, free}}
```

---

## 4. Predicting ahead

The MPC predicts $N$ steps of length $\Delta t$, holding the input constant over each step. One RK4
(4th-order Runge-Kutta) step turns the model into a step-to-step update:

```math
x_{k+1} = f_d(x_k, u_k)
```

RK4 samples the slope of the model four times inside the step (start, two midpoints, end) and averages
them:

```math
x_{k+1} = x_k + \frac{\Delta t}{6}\left(\kappa_1 + 2\kappa_2 + 2\kappa_3 + \kappa_4\right)
```

```math
\kappa_1 = f(x_k, u_k), \quad
\kappa_2 = f\!\left(x_k + \tfrac{\Delta t}{2}\kappa_1, u_k\right), \quad
\kappa_3 = f\!\left(x_k + \tfrac{\Delta t}{2}\kappa_2, u_k\right), \quad
\kappa_4 = f(x_k + \Delta t\,\kappa_3, u_k)
```

Here $f$ is the right-hand side of the four equations of motion. **Step:** $\Delta t = 0.5$ s, $N = 20$
(10 s, about 125 m at cruise). RK4 is stable for this model up to at least 1 s
([`model/x8_modes.py`](../model/x8_modes.py)).

---

## 5. The two controllers

At each time $t$: measure $x(t)$, plan the next $N$ inputs, apply the first one, repeat. The simulation
stops when the plane is within $r_G$ of the goal. Both are nonlinear MPCs solved with IPOPT (CasADi).

```mermaid
flowchart LR
    E["Energy MPC: min J_E"] --> EP["E_used, E_credit, lambda, d_N"]
    E --> SM["J_smooth"]
    B["Baseline MPC: min J_T"] --> TP["J_track, J_terminal"]
    B --> SM
    E --> C["Constraints (shared)"]
    B --> C
```

### Energy-aware MPC

```math
\min_{u_0,\dots,u_{N-1}}\; J_E, \qquad J_E = E_{used} - E_{credit} + \lambda\, d_N + J_{smooth}
```

**Battery energy used** over the horizon (summed directly, no battery state):

```math
E_{used} = \sum_{k=0}^{N-1} P_b(V_k, \delta_{t,k})\,\Delta t
```

**Credit for stored energy** (stops the plane from "saving" battery by diving):

```math
E_{credit} = \frac{E_N - E_0}{\eta_{ref}}
```

$\eta_{ref} = 0.45$ converts stored joules into battery joules (the marginal propulsion efficiency at
cruise).

**Distance to the goal** at the end of the horizon, and its price:

```math
d_N = \sqrt{(p_N - p_G)^2 + (h_N - h_G)^2}
```

$(p_G, h_G)$ is the goal. $\lambda$ (J/m) is the energy each remaining meter is expected to cost, so
$\lambda d_N$ estimates the energy to finish the trip. It starts at the still-air best range,
5.1 J/m, and after each solve is updated to what the last plan achieved:

```math
\lambda \leftarrow \frac{E_{used}^\star - E_{credit}^\star}{d_0 - d_N^\star}
```

($\star$ = from the previous solution.) This makes the controller minimize energy per meter toward the
goal, without dividing by a distance that could reach zero.

### Baseline MPC

```math
\min_{u_0,\dots,u_{N-1}}\; J_T, \qquad J_T = J_{track} + J_{terminal} + J_{smooth}
```

```math
J_{track} = \sum_{k=1}^{N-1} \tilde x_k^\top Q\,\tilde x_k, \qquad
J_{terminal} = \tilde x_N^\top P\,\tilde x_N, \qquad
\tilde x_k = x_k - x_{ref}
```

$x_{ref}$ is level cruise at the goal altitude $h_G$ and the best-range speed. $Q$ puts no weight on $p$,
so the plane moves forward freely. $P$ comes from LQR (linear quadratic regulator) on the model
linearized at cruise.

### Shared pieces

**Smooth inputs**

```math
J_{smooth} = \sum_{k=0}^{N-1} \Delta u_k^\top R\,\Delta u_k, \qquad \Delta u_k = u_k - u_{k-1}
```

**Constraints** (hard; state limits apply from step 1, since step 0 is the measured state)

| Constraint | Why |
|---|---|
| $x_{k+1} = f_d(x_k, u_k)$, $\ x_0 = x(t)$ | follow the model from the measured state |
| $0 \le \delta_{t,k} \le 1$ | throttle range |
| $-10^\circ \le \alpha_k \le 12^\circ$ | range where the lift model is valid; avoids stall |
| $\lvert\Delta u_k\rvert \le \Delta u_{max}$ | throttle and angle-of-attack rate limits |
| $V_{min} \le V_k \le V_{max}$ | stall margin and top speed |
| $h_{min} \le h_k \le h_{max}$ | ground clearance and ceiling |
| $\lvert\gamma_k\rvert \le \gamma_{max}$ | gentle climbs and dives |
| $d_0 - d_N \ge \Delta d_{min}$ (energy MPC) | keep making progress, even while $\lambda$ is catching up in a headwind |

If the solver ever fails because a limit cannot be met, slack variables (limits that can bend at a
large cost) are the planned fix.

---

<details>
<summary><b>Numbers (Skywalker X8 and initial limits)</b></summary>

| Parameter | Value | Parameter | Value |
|---|---|---|---|
| $m$ | 3.364 kg | $C_{L0}$ | 0.0867 |
| $S$ | 0.75 m² | $C_{L\alpha}$ | 4.0203 |
| $\rho$ | 1.225 kg/m³ | $C_{D0}$ | 0.0197 |
| $g$ | 9.81 m/s² | $C_{D\alpha}$ | 0.0791 |
| $k_m$ | 37.42 m/s | $C_{D\alpha^2}$ | 1.0555 |
| $S_p,\ \eta_p$ | 0.108 m², 0.248 | $\eta_0$ | 0.6 (assumed) |

| Limit | Initial value |
|---|---|
| $V_{min},\ V_{max}$ | 10.6 m/s ($1.2\times$ the speed at $\alpha = 12^\circ$), 28 m/s |
| $h_{min},\ h_{max}$ | 20 m, 300 m |
| $\gamma_{max}$ | $30^\circ$ |
| $\Delta u_{max}$ | throttle 0.5 per step, $\alpha$ $10^\circ$ per step |
| $\Delta d_{min}$, $r_G$ | 25 m per horizon, 20 m |
| $\Delta t$, $N$ | 0.5 s, 20 |

**Cruise check** (steady level flight in still air, from [`model/x8_trim.py`](../model/x8_trim.py)):

| $V$ [m/s] | $\alpha$ [deg] | $\delta_t$ | $P_b$ [W] | $P_b/V$ [J/m] | |
|---|---|---|---|---|---|
| 10.6 | 7.8 | 0.19 | 56.9 | 5.37 | least power (at the speed limit) |
| 12.4 | 5.4 | 0.19 | 63.3 | **5.11** | best range ($V_c$) |
| 18.0 | 1.9 | 0.24 | 118.8 | 6.60 | |
| 22.0 | 0.9 | 0.34 | 193.1 | 8.78 | |

</details>

<details>
<summary><b>Notes for the report</b></summary>

- The energy cost is an *economic* MPC cost (a real quantity, not a distance from a reference), so the
  standard tracking-MPC stability proof does not apply to it directly.
- $\lambda d_N$ plays the role of a terminal cost approximating the cost-to-go (energy for the rest of
  the trip), as in the course's receding-horizon theory.
- The simulated plane is integrated with a high-accuracy adaptive solver, so the MPC's RK4 model is not
  an exact copy of it.

</details>

<details>
<summary><b>Sources</b></summary>

- K. Gryte et al., "Aerodynamic modeling of the Skywalker X8 fixed-wing UAV," ICUAS 2018. Parameter
  file: <https://github.com/krisgry/x8>
- D. Reinhardt, K. Gryte, T. A. Johansen, "Modeling of the Skywalker X8 fixed-wing UAV: flight tests and
  system identification," 2022. <https://hdl.handle.net/11250/3052344> (thrust model, valid $\alpha$
  range)
- E. M. Coates et al., "Propulsion system modeling for small fixed-wing UAVs," ICUAS 2019 (thrust model).
- Bobbili et al., "Nonlinear model predictive control for trajectory tracking of differentially flat
  fixed-wing aerial systems," arXiv:2608.20655, 2026 (RK4 + multiple shooting, as in our capstone).

</details>
