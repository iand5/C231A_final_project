# Energy-aware MPC for a small fixed-wing UAV in wind

ME C231A / EE C220B final project. This page is the single source for the math; edit it directly.
Code in [`flightlab/`](../flightlab) uses the same symbols.

## Summary (read this first)

**Question.** Can an MPC that minimizes battery energy fly a small electric plane to a goal point
through wind using less energy than a well-tuned tracking MPC that holds altitude and flies the best
speed for the forecast wind, even when the forecast is wrong?

```mermaid
flowchart LR
    F["Wind forecast"] --> MPC["MPC<br/>(baseline or<br/>energy-aware)"]
    F --> ACT["Actual wind =<br/>forecast with errors"]
    ERR["Slowly drifting<br/>scale and added errors"] --> ACT
    ACT --> SIM["Plane<br/>simulation"]
    MPC -- "inputs u" ----> SIM
    SIM -- "state s" ----> MPC
    SIM --> CMP["Compare energy,<br/>time, limits"]
```

**Wind.** The controller is given a wind **forecast** (a map of wind over position, fixed in time). The
wind the plane actually flies through differs from it in two ways that drift slowly over time and that
the controller does not know: the forecast wind is **too strong or too weak** by some percentage, and
there is **extra wind the forecast missed**. Re-planning every step from the measured state is what
corrects for the errors. The simulated plane also follows throttle and angle-of-attack commands with a
short lag that the MPCs do not model ([Section 5](#simulated-plane-vs-mpc-model)).

```math
w = \underbrace{(1 + \varepsilon)}_{\text{scale error}}\ \underbrace{w_f}_{\text{forecast}} \;+\; \underbrace{e}_{\text{added error}}
```

**The plane** (Skywalker X8, 3.4 kg) is a point moving in a vertical plane. Its state is
$s = [x,\ z,\ V,\ \gamma]$: horizontal distance $x$, altitude $z$, airspeed $V$, and flight-path angle
$\gamma$ (climb angle). The controller sets the inputs $u = [\delta_t,\ \alpha]$: throttle $\delta_t$ and
angle of attack $\alpha$ (how steeply the wing meets the air).

Position changes with the plane's motion through the air plus the wind $(w_x, w_z)$:

```math
\dot x = \underbrace{V\cos\gamma}_{\text{flying forward}} + \underbrace{w_x}_{\text{wind pushes}}
\qquad\qquad
\dot z = \underbrace{V\sin\gamma}_{\text{climbing}} + \underbrace{w_z}_{\text{rising air lifts}}
```

Speed and climb angle change with thrust $T$, drag $D$, lift $L$, gravity, and changing wind:

```math
\dot V = \underbrace{\frac{T\cos\alpha - D}{m}}_{\text{thrust vs. drag}}
\qquad\underbrace{-\,g\sin\gamma}_{\text{climbing slows}}
\qquad\underbrace{-\,a_{w,V}}_{\text{wind changing}}
```

```math
\dot\gamma = \underbrace{\frac{T\sin\alpha + L}{mV}}_{\text{lift bends path up}}
\qquad\underbrace{-\,\frac{g\cos\gamma}{V}}_{\text{gravity bends it down}}
\qquad\underbrace{-\,\frac{a_{w,\gamma}}{V}}_{\text{wind changing}}
```

**The energy-aware controller** tries to minimize the energy used for the **whole trip** to the goal.
It can only see a short way ahead, so it counts the energy over its prediction window exactly and
estimates the rest:

```math
J_E = \underbrace{E_{used}}_{\text{battery spent in window}}
\;-\; \underbrace{E_{credit}}_{\text{height and speed gained}}
\;+\; \underbrace{\lambda\, d_N}_{\text{estimated energy to finish}}
```

The estimate is its weak point: the price per remaining meter $\lambda$ and the exchange rate
$\eta_{ref}$ inside $E_{credit}$ both have to be chosen ([Section 5](#5-the-two-controllers)).

**What to expect.** In still air the cheapest speed is about **12.4 m/s (5.1 J per meter)**. There are
two baselines. The **zero-wind-optimized baseline** always flies that still-air speed, like a simple autopilot.
The **wind-optimized baseline** flies the best speed for the wind it has measured over the last few
seconds (faster into a headwind or through sinking air), so it is a fair opponent: against it the
energy MPC can only win by things tracking cannot do, such as keeping height gained in rising air,
trading speed for height, and planning ahead with the forecast. Flights are scored
by their **fair energy**: battery energy corrected for height and speed gained or lost
([Metrics](#metrics-how-a-flight-is-scored)).

The rest of the page defines every piece. Each section starts with the symbols it uses.

---

## 1. Plane model

**Symbols in this section**

| Symbol | Meaning | Units |
|---|---|---|
| $s = [x,\ z,\ V,\ \gamma]$ | state | |
| $x$ | horizontal distance, toward the goal | m |
| $z$ | altitude | m |
| $V$ | airspeed: speed through the air, not over the ground | m/s |
| $\gamma$ | flight-path angle: direction of motion through the air, up from horizontal | rad |
| $u = [\delta_t,\ \alpha]$ | input | |
| $\delta_t$ | throttle, 0 (off) to 1 (full) | - |
| $\alpha$ | angle of attack: angle between the wing and the oncoming air | rad |
| $w_x,\ w_z$ | horizontal wind (+ = tailwind), vertical wind (+ = rising air) | m/s |
| $a_{w,V},\ a_{w,\gamma}$ | effect of the wind changing, along and across the flight path | m/s² |
| $T,\ L,\ D$ | thrust, lift, drag ([Section 2](#2-forces)) | N |
| $m,\ g$ | mass, gravity | kg, m/s² |

The four equations of motion are the ones in the summary.

**Wind: a forecast plus two drifting errors**

| Symbol | Meaning | Units |
|---|---|---|
| $w_{f,x}(x, z),\ w_{f,z}(x, z)$ | wind forecast given to the controller (horizontal, vertical); fixed in time | m/s |
| $\varepsilon_x(t),\ \varepsilon_z(t)$ | scale error: the forecast wind is too strong (positive) or too weak (negative) by this fraction | - |
| $e_x(t),\ e_z(t)$ | added error: wind the forecast missed entirely | m/s |
| $q$ | any one of the four errors $\varepsilon_x,\ \varepsilon_z,\ e_x,\ e_z$ | |
| $\sigma_q$ | typical size of error $q$ (its standard deviation) | as $q$ |
| $\tau$ | how long an error persists before it changes (correlation time) | s |
| $n_k$ | fresh random draw each step (standard normal) | - |

The actual wind is the forecast, scaled by the scale error, plus the added error:

```math
w_x = \underbrace{(1 + \varepsilon_x)}_{\text{scale error}}\ \underbrace{w_{f,x}(x, z)}_{\text{forecast}} + \underbrace{e_x}_{\text{added error}},
\qquad
w_z = (1 + \varepsilon_z)\ w_{f,z}(x, z) + e_z
```

The scale error makes the forecast wrong in **size** (a headwind 20% stronger than forecast); the added
error makes it wrong in **shape** (a gust or rising air where none was forecast). Each of the four errors
drifts slowly and independently: each step it keeps most of its old value and gets a small random kick.

```math
q_{k+1} = \underbrace{a\, q_k}_{\text{most of the old error}} + \underbrace{\sigma_q\sqrt{1 - a^2}\; n_k}_{\text{random kick}},
\qquad a = e^{-\Delta t/\tau}
```

$\tau$ near 0 gives an error that is new every step (it mostly averages out); a very large $\tau$ gives a
constant bias. Each error starts at a random value of typical size $\sigma_q$ (already drifted, not zero),
and is linearly interpolated between steps. The errors depend on time only and come from a fixed random
seed, so both controllers meet exactly the same errors.

The controller predicts with the forecast $w_f$ only; the simulation flies the plane through the actual
wind $w$.

**The forecast** is a sum of pieces, so each test case (and each teammate) can build its own field:

| Piece | What it describes |
|---|---|
| Uniform wind | constant headwind or tailwind, optionally a constant vertical part |
| Rising or sinking air | a smooth bump of vertical wind centered at a chosen position |
| Wind growing with altitude | horizontal wind that is stronger higher up |
| Change along the route | a smooth switch in horizontal wind partway to the goal (for example headwind to tailwind) |
| Custom | any smooth formula, written with the shared math functions so it runs in both the simulator and the controller |

Every piece must be smooth (no kinks, if-statements or table lookups), because the solver follows
derivatives along the predicted path. Initial strength is strong for the X8: headwind up to 6 m/s, tailwind
up to about 8 m/s (cruise is 12.4 m/s) and vertical bumps up to about 3 m/s. The headwind is kept at 6 m/s
so that, with 2σ forecast errors, it stays below the 10.6 m/s minimum airspeed. Rising air above 0.83 m/s, the X8's
slowest glide sink rate, lets it climb with the motor off.

When the wind the plane feels changes, its airspeed and climb angle change with it: $a_{w,V}$ and
$a_{w,\gamma}$ are that effect along and across the flight path. The wind the plane feels changes for two
reasons: it flies into a different part of the forecast, and the errors drift. The simulation includes
both; the controller predicts only the first, from the forecast. Both are zero for steady, uniform wind.

**Simplifications** (chosen to keep the model small):
- No pitch dynamics: the angle of attack is set directly, as if the plane's own pitch control were
  instant. A rate limit on $\alpha$ stands in for the delay.
- Flat ground; constant mass, gravity $g$ and air density $\rho$.

---

## 2. Forces

**Symbols in this section**

| Symbol | Meaning | Units |
|---|---|---|
| $L,\ D$ | lift (perpendicular to the oncoming air), drag (against it) | N |
| $\bar q$ | dynamic pressure: how hard the oncoming air pushes | Pa |
| $\rho$ | air density | kg/m³ |
| $S$ | wing area | m² |
| $C_L,\ C_D$ | lift and drag coefficients (dimensionless) | - |
| $C_{L0},\ C_{L\alpha}$ | lift coefficient at $\alpha = 0$, and its slope | - |
| $C_{D0},\ C_{D\alpha},\ C_{D\alpha^2}$ | drag coefficient at $\alpha = 0$, and its change with $\alpha$ and $\alpha^2$ | - |
| $T$ | thrust, along the nose | N |
| $V_d$ | speed of the air leaving the propeller | m/s |
| $S_p,\ \eta_p$ | propeller reference area, fitted propeller factor | m², - |
| $k_m$ | motor constant: $V_d$ at full throttle | m/s |

**Lift and drag**

```math
L = \underbrace{\bar q}_{\text{pressure}}\,\underbrace{S}_{\text{area}}\,\underbrace{C_L}_{\text{coeff.}},
\qquad
D = \bar q\, S\, C_D,
\qquad
\bar q = \tfrac{1}{2}\rho V^2
```

**Coefficients** (X8 model)

```math
C_L = \underbrace{C_{L0}}_{\text{lift at } \alpha = 0} + \underbrace{C_{L\alpha}\,\alpha}_{\text{more angle, more lift}}
```

```math
C_D = \underbrace{C_{D0}}_{\text{friction, shape}} + \underbrace{C_{D\alpha}\,\alpha + C_{D\alpha^2}\,\alpha^2}_{\text{cost of making lift}}
```

Lift grows with $\alpha$; drag grows faster. That trade-off is why a best cruise speed exists.

**Thrust** (air mass per second, times the speed added to it)

```math
T = \underbrace{\rho\, S_p\, \eta_p\, V_d}_{\text{air mass/s}}\underbrace{(V_d - V)}_{\text{speed added}}
```

```math
V_d = \underbrace{V}_{\text{motor off}} + \underbrace{\delta_t\,(k_m - V)}_{\text{added by throttle}}
```

Throttle moves $V_d$ from the airspeed $V$ (off) toward $k_m$ (full).

---

## 3. Battery power and energy

**Symbols in this section**

| Symbol | Meaning | Units |
|---|---|---|
| $P_b$ | power drawn from the battery | W |
| $P_{air}$ | power the propeller puts into the air | W |
| $\eta_0$ | lumped battery, speed-controller, motor and blade efficiency (assumed 0.6) | - |
| $E$ | mechanical energy: stored in height and speed | J |
| $T,\ D,\ V,\ V_d,\ \alpha,\ \gamma$ | as above | |
| $w_z,\ a_{w,V}$ | vertical wind, effect of wind changing along the path | m/s, m/s² |

**Battery power**

```math
P_b = \frac{P_{air}}{\eta_0},
\qquad
P_{air} = \underbrace{T V}_{\text{useful push}} + \underbrace{\tfrac{1}{2}\, T\, (V_d - V)}_{\text{lost in the propeller wash}}
```

$\eta_0 = 0.6$ is **assumed**, not measured.

**Mechanical energy** (height and speed are both stored energy)

```math
E = E_{kinetic} + E_{potential},
\qquad
E_{kinetic} = \tfrac{1}{2} m V^2,
\qquad
E_{potential} = m g z
```

**Energy budget** (where the plane's energy comes from and goes)

```math
\dot E = \underbrace{T V\cos\alpha}_{\text{thrust in}}
\;-\; \underbrace{D V}_{\text{drag out}}
\;+\; \underbrace{m g\, w_z}_{\text{rising air, free}}
\;-\; \underbrace{m V\, a_{w,V}}_{\text{wind changing}}
```

---

## 4. Predicting ahead

**Symbols in this section**

| Symbol | Meaning | Units |
|---|---|---|
| $k$ | step index; $s_k$, $u_k$ are the state and input at step $k$ | - |
| $\Delta t$ | time step | s |
| $N$ | number of steps the MPC looks ahead (horizon) | - |
| $f$ | the right-hand side of the four equations of motion, $\dot s = f(s, u)$ | |
| $f_d$ | one-step update, $s_{k+1} = f_d(s_k, u_k)$ | |
| $\kappa_1,\dots,\kappa_4$ | slopes of $f$ sampled inside one step | |

The MPC holds each input constant for one step and predicts the next state with one RK4
(4th-order Runge-Kutta) step, which samples the slope four times and averages them:

```math
s_{k+1} = s_k + \frac{\Delta t}{6}\Big(\underbrace{\kappa_1}_{\text{start}} + \underbrace{2\kappa_2 + 2\kappa_3}_{\text{two midpoints}} + \underbrace{\kappa_4}_{\text{end}}\Big)
```

```math
\kappa_1 = f(s_k, u_k), \quad
\kappa_2 = f\!\left(s_k + \tfrac{\Delta t}{2}\kappa_1,\ u_k\right), \quad
\kappa_3 = f\!\left(s_k + \tfrac{\Delta t}{2}\kappa_2,\ u_k\right), \quad
\kappa_4 = f(s_k + \Delta t\,\kappa_3,\ u_k)
```

**Step:** $\Delta t = 0.5$ s, $N = 20$ (10 s, about 125 m at cruise). RK4 is stable for this model up to
at least 1 s ([`tools/x8_modes.py`](../tools/x8_modes.py)).

**Why RK4 and not Euler?** Euler's method, $s_{k+1} = s_k + \Delta t\, f(s_k, u_k)$, uses only the slope
at the start of the step. It is cheaper per step but much less accurate, and for an oscillation it
adds energy every step. The plane's slow speed-height oscillation (the phugoid) would grow by about
10% per 0.5 s step with Euler, which is fake energy in a project about energy. Fixing that would need a
much smaller step and many more steps per horizon. RK4 costs four slope evaluations per step but
stays accurate at 0.5 s, and it is what our capstone's NMPC uses.

---

## 5. The two controllers

**Symbols in this section**

| Symbol | Meaning | Units |
|---|---|---|
| $(x_G,\ z_G)$ | goal position and altitude | m |
| $d_N$ | predicted distance to the goal at the end of the horizon | m |
| $\lambda$ | estimated energy per remaining meter | J/m |
| $\eta_{ref}$ | exchange rate: battery joules per joule of stored energy | - |
| $E_0,\ E_N$ | mechanical energy now and at the end of the horizon | J |
| $V_{ref,k}$ | baseline's speed reference at step $k$ ($V_c$, or the best speed for the measured wind) | m/s |
| $\bar w$, $n$ | measured wind averaged over the last $n$ control steps; $n = 10$ | m/s, - |
| $Q,\ R,\ P$ | weights on tracking error, input changes, final error | |
| $\Delta u_k = u_k - u_{k-1}$ | change in input from one step to the next | |

At each time $t$: measure the state, plan the next $N$ inputs, apply the first one, repeat. The
simulation stops when the plane is within $r_G$ of the goal. Both are nonlinear MPCs solved with IPOPT
(CasADi).

```mermaid
flowchart TB
    E["Energy MPC<br/>min J_E"] --> EP["E_used, E_credit,<br/>lambda, d_N"]
    B["Baseline MPC<br/>min J_T"] --> TP["J_track, J_terminal"]
    E --> SM["J_smooth"]
    B --> SM
    E --> C["Shared constraints"]
    B --> C
```

### Energy-aware MPC

It tries to minimize the energy used for the whole trip to the goal:

```math
J_E = \underbrace{E_{used}}_{\text{battery spent in window}}
- \underbrace{E_{credit}}_{\text{height and speed gained}}
+ \underbrace{\lambda\, d_N}_{\text{estimated energy to finish}}
+ \underbrace{J_{smooth}}_{\text{smooth inputs}}
```

**Battery energy used** over the window:

```math
E_{used} = \sum_{k=0}^{N-1} \underbrace{P_b(V_k, \delta_{t,k})}_{\text{power at step } k}\,\underbrace{\Delta t}_{\text{step}}
```

**Credit for stored energy** (stops the plane from "saving" battery by diving):

```math
E_{credit} = \frac{\overbrace{E_N - E_0}^{\text{stored energy gained}}}{\underbrace{\eta_{ref}}_{\text{exchange rate}}}
```

**Distance to the goal** at the end of the window. The plane cannot hover, so a window that reaches
past the goal must not be pushed to stop there: only the horizontal gap still **ahead** counts.

```math
d_N = \sqrt{\underbrace{\big(\max(x_G - x_N,\ 0)\big)^2}_{\text{horizontal gap still ahead}} + \underbrace{(z_N - z_G)^2}_{\text{altitude gap}}}
```

The $\max$ is replaced by a smooth version (within about 1 m) so the solver can use its derivative.

**Price per remaining meter**, updated after each solve to what the last plan achieved
($\star$ = previous solution):

```math
\lambda \leftarrow \frac{\overbrace{E_{used}^\star - E_{credit}^\star}^{\text{net energy spent}}}{\underbrace{d_0 - d_N^\star}_{\text{distance gained}}}
```

It starts at the still-air best range, 5.1 J/m, and is kept between 1 and 30 J/m. It is not updated
once the window reaches the goal ($d_N^\star$ within $r_G$), because the plan then includes flying past the
goal and no longer describes the rest of the trip.

**Open questions to test**

These are the parts of the design we expect could cause trouble. Each needs a test before we trust the
results.

| Question | Why it might matter | How we will test it |
|---|---|---|
| Does the $\lambda$ update work? | $\lambda$ estimates the energy for the rest of the trip from recent flying, not from the wind ahead. Too low and the plane may barely make progress; too high and it may rush. It may lag for a few solves after a sudden headwind. | Run the headwind and wind-change cases; plot $\lambda$ over time; compare against a fixed $\lambda$; check how often the minimum-progress constraint is active. |
| How sensitive is it to $\eta_{ref}$? | $\eta_{ref}$ sets how much stored height and speed are worth. Too low may make the plane climb for no reason; too high may make it give up altitude to save battery. | Still-air runs with $\eta_{ref}$ from 0.35 to 0.6: altitude should stay level at the right value. Repeat on a wind case and compare total energy. |
| Is a 10 s window long enough? | The plane only sees about 125 m ahead; wind beyond that only enters through $\lambda$. | Repeat the rising-air case with $N$ = 10, 20, 40 and compare energy and solve time. |
| Does it reach the goal reliably? | The goal only enters through $\lambda d_N$ and the progress constraint. Without the goal cone (below), a plane that climbed in rising air passed the goal too high to recover. | Goal above and below the starting altitude; check the final miss distance. |
| Does the cost match the metric? | The cost prices stored energy with $\eta_{ref}$; the fair energy metric uses the same price, so the two agree. Remaining mismatch: energy the plan spends *after* passing the goal is counted. Emergent behavior seen: near the goal it slows toward $V_{min}$ and arrives at the edge of the goal region. | Compare battery and fair energy; check the final altitude error and the time spent near $V_{min}$. |
| How much forecast error can it handle? | The plan is built on the forecast; the real wind differs by the scale errors $\varepsilon$ and added errors $e$. Savings over the baseline may shrink or vanish as the errors grow. | Sweep the error sizes $\sigma_q$ (and $\tau$), scale and added errors separately, and plot energy saved versus forecast error, for both controllers. |
| Does it stay stable? | It is an *economic* MPC (it minimizes a real quantity, not a distance from a reference), so the standard tracking-MPC stability proof does not apply directly. | Watch for oscillating speed or altitude in the still-air and steady-wind cases. |

### Baseline MPCs

Both baselines track a path and an airspeed reference $V_{ref}$, and ignore the battery:

| Baseline | Speed reference $V_{ref}$ | Path | Uses the forecast? |
|---|---|---|---|
| **Zero-wind optimized** (`Baseline_zero_wind_optimized`) | still-air best-range speed $V_c$ = 12.35 m/s, whatever the wind | the straight line from start to goal, also when they are at different altitudes | no |
| **Wind optimized** (`Baseline_wind_optimized`) | best speed for the measured wind, averaged over the last 5 s | level flight at the goal altitude | no |

The code also keeps a third version, `Baseline_forecast_wind_optimized`, which uses the best speed for the forecast
wind along the predicted path. It is not part of the standard runs.

Cost:

```math
J_T = \underbrace{J_{track}}_{\text{stay near the reference}} + \underbrace{J_{terminal}}_{\text{end near it}} + \underbrace{J_{smooth}}_{\text{smooth inputs}}
```

```math
J_{track} = \sum_{k=1}^{N-1} \tilde s_k^\top Q\,\tilde s_k,
\qquad
J_{terminal} = \tilde s_N^\top P\,\tilde s_N,
\qquad
\tilde s_k = \underbrace{[z_k - z_G,\ V_k - V_{ref,k},\ \gamma_k]}_{\text{error from level flight at the reference speed}}
```

The zero-wind baseline measures the error from the straight line instead of from level flight:

```math
\tilde s_k = [z_k - z_{line}(x_k),\ V_k - V_c,\ \gamma_k - \gamma_{line}],
\qquad
z_{line}(x) = z_0 + \frac{z_G - z_0}{x_G - x_0}\,(x - x_0),
\qquad
\gamma_{line} = \arctan\frac{z_G - z_0}{x_G - x_0}
```

where $(x_0, z_0)$ is the start point. Its altitude weight is larger (2 instead of 0.2), because it
must stay on the line, and so is its flight-path-angle weight (8000 instead of 2000), which damps the
altitude error. In strong rising air the plane cannot hold both the line and $V_c$ (with the motor
off it still climbs); with the smaller angle weight it oscillates there.

$Q$ puts no weight on $x$, so the plane
moves forward freely. $P$ comes from LQR (linear quadratic regulator) on the model linearized at
still-air cruise.

**Speed to fly (wind-optimized baseline).** A pilot flies faster into a headwind or through sinking air
and slower in a tailwind or rising air. The wind-optimized baseline does the same. Every 0.5 s it reads
the wind at the plane, as an autopilot does from GPS ground velocity minus air velocity, and averages
the last $n$ readings:

```math
\bar w = \frac{1}{n} \sum_{j=0}^{n-1} \underbrace{w(t - j\Delta t)}_{\text{wind measured } j \text{ steps ago}},
\qquad n = 10 \ (5\ \text{s})
```

The window is long enough to smooth out noise but short enough to follow a change in the wind within a
few seconds. The simulator has no sensor noise yet, so for now the average only adds a short delay.
$V_{ref}$ is the airspeed that minimizes battery energy per meter of ground while holding altitude in
the wind $\bar w$, and is held constant over the horizon:

```math
V_{ref}(w_x, w_z) = \arg\min_V \frac{\overbrace{P_b\big(V,\ \delta_t(V, \gamma_a)\big)}^{\text{power to hold altitude}}}{\underbrace{V\cos\gamma_a + w_x}_{\text{ground speed}}},
\qquad
\underbrace{V\sin\gamma_a = -w_z}_{\text{climb through the air cancels the vertical wind}}
```

It is computed once as a table over $(w_x, w_z)$ (examples: 12.3 m/s in still air, 14.8 m/s in a 6 m/s
headwind, 11.2 m/s in an 8 m/s tailwind) and kept at least 0.5 m/s above $V_{min}$, because tracking a
speed that sits on the minimum-speed limit made the controller chatter. The zero-wind-optimized baseline shows
what this is worth: flying the still-air speed in a 6 m/s headwind costs about 8% more.

**Tuning** (same effort as the energy MPC, on the rising-air, mixed and goal-altitude cases with
forecast errors and actuator lag, picking the lowest fair energy):
$Q = \mathrm{diag}(0.2,\ 50,\ 2000)$ in J per unit error squared. A light altitude weight lets it keep
some height gained in rising air.

### Shared pieces

**Smooth inputs**

```math
J_{smooth} = \sum_{k=0}^{N-1} \Delta u_k^\top R\,\Delta u_k
= \sum_{k=0}^{N-1} \Big( \underbrace{r_t\,(\delta_{t,k} - \delta_{t,k-1})^2}_{\text{throttle change}}
+ \underbrace{r_\alpha\,(\alpha_k - \alpha_{k-1})^2}_{\text{angle-of-attack change}} \Big)
```

$R = \mathrm{diag}(r_t, r_\alpha)$ holds one weight per input. The first change, $\Delta u_0$, is measured
from the input applied at the last time step, so the new plan starts smoothly from what the plane is
doing now.

Why it is needed:
- **Without it the energy MPC tends to "bang" the throttle.** Battery power is close to linear in
  throttle over short stretches, and an optimizer minimizing something nearly linear pushes inputs to
  their limits: full throttle, then off, then full again. That wears the motor, is unrealistic, and
  violates the instant-response assumption.
- **It respects the missing pitch dynamics.** The model lets $\alpha$ change instantly; penalizing
  changes (on top of the hard rate limit) keeps the plan within what the real plane's pitch control can
  follow.
- **It helps the solver.** The squared terms make the problem better conditioned, so IPOPT converges
  faster and more reliably.

**Tuning.** In the energy MPC every other term is in joules, so $r_t$ and $r_\alpha$ are "joules of
penalty per unit of change squared". Start small, so smoothing never outweighs real energy savings, and
raise them only until the inputs stop chattering. The baseline uses the same $R$, so differences between
the two controllers come from the energy cost, not from smoothing. Chosen: $r_t = 100$,
$r_\alpha = 20000$ (with the actuator lag, a lighter $r_\alpha$ let the angle of attack chatter; the
heavier one cost the energy MPC nothing).

**Constraints** (hard; state limits apply from step 1, since step 0 is the measured state)

| Constraint | Why |
|---|---|
| $s_{k+1} = f_d(s_k, u_k)$, $\ s_0 = s(t)$ | follow the model from the measured state |
| $0 \le \delta_{t,k} \le 1$ | throttle range |
| $-10^\circ \le \alpha_k \le 12^\circ$ | range where the lift model is valid; avoids stall |
| $\lvert\Delta u_k\rvert \le \Delta u_{max}$ | throttle and angle-of-attack rate limits |
| $V_{min} + 0.3 \le V_k \le V_{max}$ | stall margin and top speed; the 0.3 m/s back-off covers the lag and wind error that carry the real plane past the plan |
| $z_{min} \le z_k \le z_{max}$ | ground clearance and ceiling |
| $\lvert\gamma_k\rvert \le \gamma_{max}$ | gentle climbs and dives |
| $\lvert z_k - z_G\rvert \le r_G/2 + c\,\max(x_G - x_k,\ 0)$ | **goal cone**, $c = 0.1$: the window only sees about 125 m ahead and the plane cannot turn back, so the altitude gap must shrink as the goal gets closer |
| $d_N \le \max(d_0 - \Delta d_{min},\ r_G/2)$ (energy MPC) | keep making progress, even while $\lambda$ catches up; relaxed near the end so it never asks for more than reaching the goal |

The state limits (speed, altitude, climb angle, goal cone) are **soft**: each may bend by a slack
variable that costs $10^4$ per unit (plus its square). This is an exact penalty: when the limits can be
met the slack is zero, and when the wind error or the lag has already pushed the plane onto a limit the
solver still returns a plan instead of failing.

### Simulated plane vs. MPC model

The MPCs plan with the 4-state model above and the forecast wind. The simulated plane differs in two
ways: it feels the true wind (forecast with errors), and its throttle and angle of attack follow the
commands with first-order lags, standing in for the motor response and the pitch dynamics the
point-mass model leaves out:

```math
\dot\delta_{t,act} = \frac{\delta_t - \delta_{t,act}}{\underbrace{\tau_t}_{0.2\ \text{s}}},
\qquad
\dot\alpha_{act} = \frac{\alpha - \alpha_{act}}{\underbrace{\tau_\alpha}_{0.3\ \text{s}}}
```

Both time constants are assumed. The simulator can turn the lag off to separate its effect.

### Metrics: how a flight is scored

The headline number is the **fair energy**: battery energy used, corrected for the stored energy
gained or lost between start and finish, at the same exchange rate the energy MPC uses.

```math
E_{fair} = \underbrace{E_b}_{\text{battery used}} \;-\; \frac{\overbrace{E_{end} - E_{start}}^{\text{height and speed gained}}}{\underbrace{\eta_{ref}}_{\text{exchange rate}}}
```

Without it a controller could "save" battery by arriving lower or slower: the goal region has a 20 m
radius, and 20 m of height is about 660 J, roughly 9% of a 1.5 km trip. Also reported for every flight:
time, whether it reached the goal, final altitude error, time below $V_{min}$, throttle travel, solve
time, solver failures and the largest slack ([`analysis/metrics.py`](../analysis/metrics.py)).

---

## 6. Possible improvements (after the current design is tested)

Three areas. Within this project we may only do the first part of the first one.

1. **Wind estimator** (the controller no longer knows the wind field).
   - *Estimate and predict from measurements* (our stretch goal). Measure the wind as the ground
     velocity minus the air velocity. Filter out the measurement noise (for example with a Kalman filter)
     and track both the wind and how fast it is changing. Use that to predict the wind over the horizon.
     This is the course's disturbance-estimation idea. Compare three versions of the energy MPC: true
     wind (best possible), estimated wind, and no wind.
   - *Use knowledge of ground features* (further stretch). Predict wind from terrain, for example rising
     air over a ridge. To avoid cheating off our own simple wind model, the true wind would then have
     to come from a fluids (CFD) simulation.
2. **Two layers.**
   - A slow planner chooses the route: speed and altitude over the whole trip.
   - A fast controller follows it with body-rate commands.
   - This keeps the plane in feasible flight, and lets the fast layer use more complex, realistic
     dynamics. It is the structure of our capstone.
3. **More accurate model.**
   - Full 6-DOF (six degrees of freedom) rigid-body dynamics: pitch, roll and yaw motion with real
     moments, instead of setting the angle of attack directly.
   - Full 3D kinematics instead of the vertical plane: heading and sideways position, so the plane can
     turn and route around wind.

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
| $z_{min},\ z_{max}$ | 20 m, 300 m |
| $\gamma_{max}$ | $30^\circ$ |
| $\Delta u_{max}$ | throttle 0.5 per step, $\alpha$ $10^\circ$ per step |
| $\Delta d_{min}$, $r_G$ | 25 m per horizon, 20 m |
| Forecast strength | headwind 6 m/s, tailwind up to about 8 m/s, vertical up to about 3 m/s |
| $\sigma_q$ for scale errors $\varepsilon_x,\ \varepsilon_z$ | 0.2 (20%) each (to be swept) |
| $\sigma_q$ for added errors $e_x,\ e_z$ | 0.5 m/s horizontal, 0.3 m/s vertical (to be swept) |
| $\tau$ (all errors) | 30 s (to be swept) |
| $\Delta t$, $N$ | 0.5 s, 20 |
| Actuator lag $\tau_t,\ \tau_\alpha$ (simulated plane only) | 0.2 s, 0.3 s (assumed) |
| Goal cone slope $c$, $V_{min}$ back-off | 0.1, 0.3 m/s |
| $R = \mathrm{diag}(r_t, r_\alpha)$ (both MPCs) | 100, 20000 J per unit change squared |
| Baseline $Q$ on $[z, V, \gamma]$ | 0.2, 50, 2000 J per unit error squared (zero-wind baseline, on the line: 2, 50, 8000) |

**Cruise check** (steady level flight in still air, from [`tools/x8_trim.py`](../tools/x8_trim.py)):

| $V$ [m/s] | $\alpha$ [deg] | $\delta_t$ | $P_b$ [W] | $P_b/V$ [J/m] | |
|---|---|---|---|---|---|
| 10.6 | 7.8 | 0.19 | 56.9 | 5.37 | least power (at the speed limit) |
| 12.4 | 5.4 | 0.19 | 63.3 | **5.11** | best range |
| 18.0 | 1.9 | 0.24 | 118.8 | 6.60 | |
| 22.0 | 0.9 | 0.34 | 193.1 | 8.78 | |

</details>

<details>
<summary><b>Notes for the report</b></summary>

- $\lambda d_N$ plays the role of a terminal cost approximating the cost-to-go (energy for the rest of
  the trip), as in the course's receding-horizon theory.
- The simulated plane is integrated with fine fixed RK4 substeps (0.02 s, inputs held for each 0.5 s
  MPC step), feels the true wind and has actuator lag, so the MPC's 0.5 s RK4 forecast model is not an
  exact copy of it.
- Both controllers share the model, forecast, limits, goal cone, $R$, solver settings and start; the
  baseline's weights were tuned with the same effort as the energy MPC's ($\eta_{ref}$, $N$, $\lambda$
  update).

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
