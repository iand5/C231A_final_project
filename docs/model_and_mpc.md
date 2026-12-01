# Energy-aware MPC for a small fixed-wing UAV in wind: model and math

ME C231A / EE C220B final project. This page is the single source for the math. Edit it directly
(GitHub web editor or a pull request). Code in [`model/x8_params.py`](../model/x8_params.py) follows the
same symbols.

**How to read it.** Each top-level equation is written in terms of named pieces, and the section below
it defines each piece. Nothing is derived; if you need a derivation, ask in an issue.

**Contents**
1. [Big picture](#1-big-picture)
2. [Symbols](#2-symbols)
3. [Aircraft model](#3-aircraft-model)
4. [Wind](#4-wind)
5. [Forces and moment](#5-forces-and-moment)
6. [Propulsion and battery](#6-propulsion-and-battery)
7. [Energy](#7-energy)
8. [Time steps (discretization)](#8-time-steps-discretization)
9. [The two MPC problems](#9-the-two-mpc-problems)
10. [Numbers (Skywalker X8)](#10-numbers-skywalker-x8)
11. [Sources](#11-sources)

---

## 1. Big picture

We simulate a small electric plane (Skywalker X8) flying in a vertical plane (forward and up/down)
toward a goal through a known wind field. Two nonlinear MPCs (NMPCs) fly it with the same model and
limits:

- **Baseline:** holds a cruise altitude and airspeed, ignores the battery.
- **Energy-aware:** minimizes battery energy per meter of progress toward the goal.

```mermaid
flowchart LR
    W["Wind field w(p, h)"] --> MPC
    MPC["NMPC<br/>baseline or energy-aware"] -->|"throttle, elevator"| SIM["Aircraft simulation"]
    SIM -->|"measured state x"| MPC
    SIM --> CMP["Compare: battery energy,<br/>flight time, limits, solve time"]
```

How the model pieces depend on each other (an arrow means "is built from"):

```mermaid
flowchart LR
    X["State and input"] --> F["Dynamics: x_dot = f(x, u)"]
    F --> POS["Position"]
    F --> NEW["Speed and flight path"]
    F --> PIT["Pitch"]
    F --> BAT["Battery used"]
    POS --> WIND["Wind"]
    NEW --> WIND
    NEW --> ANG["Angles"]
    NEW --> AERO["Lift, drag, moment"]
    NEW --> THR["Thrust"]
    PIT --> AERO
    BAT --> PB["Battery power"]
    AERO --> Q["Dynamic pressure"]
    AERO --> COEF["Coefficients"]
    THR --> VD["Air leaving propeller"]
    PB --> PAIR["Power into the air"]
```

---

## 2. Symbols

| Symbol | Meaning | Units |
|---|---|---|
| $p$ | horizontal position, toward the goal | m |
| $h$ | altitude | m |
| $V$ | airspeed (speed through the air, not over the ground) | m/s |
| $\gamma$ | flight-path angle: direction of motion through the air, up from horizontal | rad |
| $\theta$ | pitch angle: direction the nose points, up from horizontal | rad |
| $\omega$ | pitch rate (positive nose up) | rad/s |
| $E_b$ | battery energy used so far | J |
| $\delta_t$ | throttle, 0 (off) to 1 (full) | - |
| $\delta_e$ | elevator (elevon) deflection, positive trailing edge down | rad |
| $w_x,\ w_h$ | horizontal wind (+ = tailwind), vertical wind (+ = rising air) | m/s |
| $\alpha$ | angle of attack: angle between nose and oncoming air | rad |
| $T$ | thrust, along the nose | N |
| $L,\ D$ | lift (perpendicular to oncoming air), drag (against it) | N |
| $M$ | pitching moment | N m |
| $P_b$ | battery power | W |
| $m,\ g,\ \rho$ | mass, gravity, air density | kg, m/s², kg/m³ |
| $I_{yy}$ | pitch moment of inertia | kg m² |
| $S,\ \bar c$ | wing area, mean chord | m², m |

---

## 3. Aircraft model

State and input:

```math
x = \begin{bmatrix} p & h & V & \gamma & \theta & \omega & E_b \end{bmatrix}^\top, \qquad
u = \begin{bmatrix} \delta_t & \delta_e \end{bmatrix}^\top
```

Dynamics:

```math
\dot x = f(x, u) = \begin{bmatrix} \dot p & \dot h & \dot V & \dot\gamma & \dot\theta & \dot\omega & \dot E_b \end{bmatrix}^\top
```

**Position** (ground velocity = air velocity + wind):

```math
\dot p = V\cos\gamma + w_x, \qquad \dot h = V\sin\gamma + w_h
```

**Speed and flight path** (Newton's law along and across the path):

```math
\dot V = \underbrace{\frac{T\cos\alpha - D}{m}}_{\text{thrust vs. drag}} \; \underbrace{-\, g\sin\gamma}_{\text{climbing slows}} \; \underbrace{-\, \dot w^\top e_V}_{\text{wind change}}
```

```math
\dot\gamma = \underbrace{\frac{T\sin\alpha + L}{mV}}_{\text{lift bends path up}} \; \underbrace{-\, \frac{g\cos\gamma}{V}}_{\text{gravity bends it down}} \; \underbrace{-\, \frac{\dot w^\top e_n}{V}}_{\text{wind change}}
```

**Pitch and battery:**

```math
\dot\theta = \omega, \qquad \dot\omega = \frac{M}{I_{yy}}, \qquad \dot E_b = P_b
```

**Angles and directions** used above:

```math
\alpha = \theta - \gamma, \qquad
e_V = \begin{bmatrix} \cos\gamma \\ \sin\gamma \end{bmatrix}, \qquad
e_n = \begin{bmatrix} -\sin\gamma \\ \cos\gamma \end{bmatrix}
```

$e_V$ points along the motion through the air; $e_n$ is perpendicular to it (rotated 90° up).

**Assumptions:** rigid aircraft, flat ground, constant mass, gravity and air density; thrust along the
nose through the center of gravity; throttle and elevator respond instantly.

---

## 4. Wind

The wind is any smooth field that does not change in time:

```math
w(p, h) = \begin{bmatrix} w_x(p,h) \\ w_h(p,h) \end{bmatrix}
```

The plane still feels it change as it flies through it:

```math
\dot w = J_w \begin{bmatrix} \dot p \\ \dot h \end{bmatrix}, \qquad
J_w = \begin{bmatrix} \partial w_x/\partial p & \partial w_x/\partial h \\ \partial w_h/\partial p & \partial w_h/\partial h \end{bmatrix}
```

$J_w$ is how much the wind changes per meter moved. For uniform wind, $J_w = 0$ and $\dot w = 0$.

---

## 5. Forces and moment

```math
L = \bar q\, S\, C_L, \qquad D = \bar q\, S\, C_D, \qquad M = \bar q\, S\, \bar c\, C_m
```

**Dynamic pressure and scaled pitch rate:**

```math
\bar q = \tfrac{1}{2}\rho V^2, \qquad \hat\omega = \frac{\bar c\,\omega}{2V}
```

**Coefficients** (X8 model, angles in radians):

```math
C_L = \underbrace{C_{L0} + C_{L\alpha}\alpha}_{\text{wing angle}} + \underbrace{C_{L\omega}\hat\omega}_{\text{pitching}} + \underbrace{C_{L\delta}\delta_e}_{\text{elevator}}
```

```math
C_D = \underbrace{C_{D0}}_{\text{friction, shape}} + \underbrace{C_{D\alpha}\alpha + C_{D\alpha^2}\alpha^2}_{\text{cost of making lift}} + \underbrace{C_{D\delta^2}\delta_e^2}_{\text{elevator}}
```

```math
C_m = \underbrace{C_{m0} + C_{m\alpha}\alpha}_{\text{static stability}} + \underbrace{C_{m\omega}\hat\omega}_{\text{pitch damping}} + \underbrace{C_{m\delta}\delta_e}_{\text{elevator control}}
```

The linear model holds for $\alpha \in [-10^\circ, 12^\circ]$, so that range is a constraint. $C_{m\alpha} < 0$
means the plane is statically stable (a nose-up disturbance pushes the nose back down).

---

## 6. Propulsion and battery

**Battery power:**

```math
P_b = \frac{P_{air}}{\eta_0}
```

$\eta_0$ lumps battery, speed-controller, motor and blade losses. **Assumed 0.6** (not measured).

**Power into the air** (momentum theory):

```math
P_{air} = P_{useful} + P_{wash}, \qquad
P_{useful} = T V, \qquad
P_{wash} = \tfrac{1}{2}\, T\, (V_d - V)
```

$P_{wash}$ is energy left behind in the propeller wash.

**Thrust:**

```math
T = \underbrace{\rho\, S_p\, \eta_p\, V_d}_{\text{air mass per second}}\; \underbrace{(V_d - V)}_{\text{speed added}}
```

**Air leaving the propeller** (throttle moves it from $V$ toward $k_m$):

```math
V_d = V + \delta_t\,(k_m - V)
```

**Exchange rate** between stored energy and battery energy, used by the energy MPC:

```math
\eta_{ref} = \left.\frac{\partial (TV)}{\partial P_b}\right|_{\text{cruise}} \approx 0.46
```

---

## 7. Energy

**Mechanical energy** (speed measured through the air):

```math
E = E_{kinetic} + E_{potential}, \qquad E_{kinetic} = \tfrac{1}{2} m V^2, \qquad E_{potential} = m g h
```

**Energy budget:**

```math
\dot E = P_{thrust} - P_{drag} + P_{rise} - P_{wind}
```

```math
P_{thrust} = T V\cos\alpha, \qquad P_{drag} = D V, \qquad P_{rise} = m g\, w_h, \qquad P_{wind} = m V\, \dot w^\top e_V
```

Drag always removes energy; the battery adds it through thrust; rising air adds it for free. An
energy-aware controller should use less throttle in rising air and cross sinking air quickly.

---

## 8. Time steps (discretization)

Inputs are held constant over each step of length $\Delta t$; one RK4 (4th-order Runge-Kutta) step
predicts the next state:

```math
x_{k+1} = f_d(x_k, u_k) = x_k + \frac{\Delta t}{6}\left(\kappa_1 + 2\kappa_2 + 2\kappa_3 + \kappa_4\right)
```

**RK4 slopes** (the slope of $f$ at the start, two midpoints, and the end of the step):

```math
\kappa_1 = f(x_k, u_k), \quad
\kappa_2 = f\!\left(x_k + \tfrac{\Delta t}{2}\kappa_1, u_k\right), \quad
\kappa_3 = f\!\left(x_k + \tfrac{\Delta t}{2}\kappa_2, u_k\right), \quad
\kappa_4 = f(x_k + \Delta t\,\kappa_3, u_k)
```

**Step size:** $\Delta t = 0.1$ s, horizon $N = 100$ (10 s). The fast pitch oscillation makes RK4
unstable at $\Delta t = 0.2$ s above about 18 m/s (checked by [`model/x8_modes.py`](../model/x8_modes.py)).
The simulated "real" plane uses a high-accuracy adaptive solver instead, so the MPC model is not an
exact copy of it.

---

## 9. The two MPC problems

At each time $t$: measure $x(t)$, solve over the next $N$ steps, apply the first input, repeat. Both
are solved with IPOPT through CasADi (multiple shooting).

```mermaid
flowchart LR
    E["Energy NMPC<br/>min J_E"] --> EP["Energy cost pieces"]
    E --> SH["Shared cost pieces"]
    B["Baseline NMPC<br/>min J_T"] --> TP["Tracking cost pieces"]
    B --> SH
    E --> C["Constraints"]
    B --> C
    C --> G["Goal in reach"]
    C --> TS["Time steps (RK4)"]
```

### Energy NMPC

```math
\min_{u_0,\dots,u_{N-1}} \; J_E \quad \text{subject to the constraints below}
```

```math
J_E = \frac{E_{used} - E_{credit}}{\Delta d} + J_{smooth} + J_{slack}
```

**Energy cost pieces:**

```math
E_{used} = E_{b,N} - E_{b,0}, \qquad
E_{credit} = \frac{E_N - E_0}{\eta_{ref}}, \qquad
\Delta d = d_0 - d_N
```

```math
d_k = \sqrt{(p_k - p_G)^2 + (h_k - h_G)^2}
```

$E_{credit}$ stops the plane from "saving" battery by diving. $(p_G, h_G)$ is the goal and $d_k$ the
predicted distance to it.

### Baseline NMPC

```math
\min_{u_0,\dots,u_{N-1}} \; J_T \quad \text{subject to the constraints below}
```

```math
J_T = J_{track} + J_{terminal} + J_{smooth} + J_{slack}
```

**Tracking cost pieces:**

```math
J_{track} = \sum_{k=0}^{N-1} \tilde x_k^\top Q\, \tilde x_k, \qquad
J_{terminal} = \tilde x_N^\top P\, \tilde x_N, \qquad
\tilde x_k = x_k - x_{ref}
```

$x_{ref}$ is cruise at the goal altitude and $V_c = 13.6$ m/s. $Q$ has zero weight on $p$ and $E_b$.
$P$ comes from LQR (linear quadratic regulator) on the model linearized at cruise.

### Shared cost pieces

```math
J_{smooth} = \sum_{k=0}^{N-1} \Delta u_k^\top R\, \Delta u_k, \qquad
J_{slack} = c_s \sum_{k=0}^{N} \mathbf{1}^\top s_k, \qquad
\Delta u_k = u_k - u_{k-1}
```

$J_{smooth}$ keeps the inputs smooth; $J_{slack}$ heavily penalizes the slack variables $s_k$ that let
speed, angle of attack and altitude limits bend slightly instead of making the problem unsolvable.

### Constraints (both controllers)

| Constraint | Why |
|---|---|
| $x_{k+1} = f_d(x_k, u_k)$ | obey the model |
| $x_0 = x(t)$ | start from the measurement |
| $0 \le \delta_{t,k} \le 1,\ \ \lvert\delta_{e,k}\rvert \le 25^\circ$ | actuator limits |
| $\lvert\Delta u_k\rvert \le \Delta u_{max}$ | actuator rate limits |
| $V_{min} - s_V \le V_k \le V_{max} + s_V$ | stall margin, top speed (soft) |
| $\alpha_{min} - s_\alpha \le \theta_k - \gamma_k \le \alpha_{max} + s_\alpha$ | aero model valid, no stall (soft) |
| $h_{min} - s_h \le h_k \le h_{max} + s_h$ | ground clearance, ceiling (soft) |
| $\lvert\gamma_k\rvert \le \gamma_{max},\ \ \lvert\omega_k\rvert \le \omega_{max},\ \ s_k \ge 0$ | gentle maneuvers |
| far from goal: $\Delta d \ge \Delta d_{min}$ | keep making progress |
| goal in reach: $d_N \le r_G$ | arrive in the goal region |

**Goal in reach** (then the horizon shrinks so the last step lands on the goal):

```math
d_0 \le N\,\Delta t\,\bar v_g \;\Rightarrow\; N = \left\lceil \frac{d_0}{\bar v_g\,\Delta t} \right\rceil
```

$r_G$ is the goal radius and $\bar v_g$ the expected ground speed.

The energy cost is an *economic* MPC cost (a real quantity, not distance from a reference), so the
standard tracking-MPC stability proof does not apply to it directly.

---

## 10. Numbers (Skywalker X8)

| Parameter | Value | Parameter | Value |
|---|---|---|---|
| $m$ | 3.364 kg | $C_{D0}$ | 0.0197 |
| $I_{yy}$ | 0.14 kg m² | $C_{D\alpha}$ | 0.0791 |
| $S$ | 0.75 m² | $C_{D\alpha^2}$ | 1.0555 |
| $\bar c$ | 0.357 m | $C_{D\delta^2}$ | 0.0633 |
| $\rho$ | 1.225 kg/m³ | $C_{m0}$ | 0.0228 |
| $C_{L0}$ | 0.0867 | $C_{m\alpha}$ | -0.4629 |
| $C_{L\alpha}$ | 4.0203 | $C_{m\omega}$ | -1.3012 |
| $C_{L\omega}$ | 3.87 | $C_{m\delta}$ | -0.2292 |
| $C_{L\delta}$ | 0.2781 | $k_m$ | 37.42 m/s |
| $S_p,\ \eta_p$ | 0.108 m², 0.248 | $\eta_0$ | 0.6 (assumed) |

**Initial limits:** $V \in [10.6, 28]$ m/s, $\alpha \in [-10^\circ, 12^\circ]$, $h \in [20, 300]$ m,
$\gamma_{max} = 30^\circ$, $\omega_{max} = 2$ rad/s, $r_G = 20$ m, $\Delta d_{min} = 50$ m per horizon.

**Cruise check** (steady level flight, still air; from [`model/x8_trim.py`](../model/x8_trim.py)):

| $V$ [m/s] | $\alpha$ [deg] | $\delta_e$ [deg] | $\delta_t$ | $P_b$ [W] | $P_b/V$ [J/m] | |
|---|---|---|---|---|---|---|
| 11.2 | 7.6 | -9.6 | 0.20 | 66.8 | 5.99 | best endurance |
| 13.6 | 4.5 | -3.5 | 0.20 | 73.5 | **5.43** | best range ($V_c$) |
| 18.0 | 1.8 | 2.1 | 0.24 | 117.2 | 6.51 | |
| 22.0 | 0.6 | 4.6 | 0.34 | 191.3 | 8.70 | |

In still air the energy MPC should settle near $V_c = 13.6$ m/s, a good first test.

---

## 11. Sources

- K. Gryte et al., "Aerodynamic modeling of the Skywalker X8 fixed-wing UAV," ICUAS 2018.
  Parameter file: <https://github.com/krisgry/x8>
- D. Reinhardt, K. Gryte, T. A. Johansen, "Modeling of the Skywalker X8 fixed-wing UAV: flight tests
  and system identification," 2022. <https://hdl.handle.net/11250/3052344> (thrust model, $I_{yy}$,
  valid $\alpha$ range)
- E. M. Coates et al., "Propulsion system modeling for small fixed-wing UAVs," ICUAS 2019 (thrust model).
- Bobbili et al., "Nonlinear model predictive control for trajectory tracking of differentially flat
  fixed-wing aerial systems," arXiv:2608.20655, 2026 (RK4 + multiple shooting, as in our capstone).
