# Wind-aware MPC for a small fixed-wing UAV

ME C231A / EE C220B final project. This page is the single source for the math; edit it directly.
Code in [`flightlab/`](../flightlab), [`experiments/pitch_rate.py`](../experiments/pitch_rate.py) and
[`experiments/energy_rate.py`](../experiments/energy_rate.py) uses the same symbols.

## The question

Can an MPC that chooses both its airspeed and its climb angle from the battery energy per meter
(counting height gained or lost) reach a goal point using less battery energy than one that holds a
straight line at the best speed for the horizontal wind, even when the wind forecast is wrong?

```mermaid
flowchart LR
    F["Wind forecast"] --> MPC["MPC<br/>(line baseline<br/>or energy MPC)"]
    F --> ACT["Actual wind =<br/>forecast with errors"]
    ERR["Slowly drifting<br/>scale and added errors"] --> ACT
    ACT --> SIM["Plane<br/>simulation"]
    MPC -- "inputs u" ----> SIM
    SIM -- "state s" ----> MPC
    SIM --> CMP["Compare energy,<br/>time, limits"]
```

The plane (Skywalker X8, 3.4 kg) flies to a goal 1 m across: 1500 m away at its starting altitude of
100 m in the main cases, and 600 to 4000 m away, up to 180 m higher or lower, in the tuning and test
sets ([Section 4.3](#43-tuning)). Its state is
$s = [x,\ z,\ V,\ \gamma,\ \theta]$ (distance, altitude, airspeed, climb angle, pitch angle) and the
controller sets $u = [\delta_t,\ q]$ (throttle, pitch rate). The angle of attack follows from the
state, $\alpha = \theta - \gamma$. All controllers re-plan every 0.5 s over the next 10 s with the same
model, limits, smoothing, arrival pull, solver (CasADi + IPOPT) and measured wind; they differ in what
they track.

| | [1.8 Strict line](#18-simplest-baseline-the-strict-line-at-cruise-speed) | [1. Baseline](#1-baseline-follow-the-line-at-the-best-speed-for-the-horizontal-wind) | [2. Energy MPC](#2-energy-mpc-choose-speed-and-climb-angle-from-the-energy-per-meter) |
|---|---|---|---|
| Code | `PitchLineZWArrive` | `PitchLineWX` | `PitchEnergyVGFunnel` |
| Path | exactly the straight line from the start to the goal (±0.5 m) | near the straight line | free inside a soft funnel that narrows toward the goal altitude |
| Speed it aims for | still-air best-range speed $V_C$ = 12.35 m/s | best speed for the measured horizontal wind | $V^*$ that minimizes $e(V,\gamma)$ |
| Climb angle it aims for | along the line | along the line | $\gamma^*$ that minimizes $e(V,\gamma)$ |
| Wind it uses | none | measured $w_x$ | measured $w_x$ and $w_z$, and $\eta$ averaged over 3 s |

The baseline (`PitchLineWX`) is the one to beat and the one the tuning compares against; the strict
line is the simplest reference. All three run with `python -m experiments.main_pair --eta vgf3`
([Section 4.1](#41-main-cases)).

Flights are scored by their **fair energy**: battery energy corrected for height and speed gained or
lost ([Section 4](#4-how-a-flight-is-scored)). The plane model, wind, forces and battery are defined
in Sections [5](#5-plane-model) to [8](#8-predicting-ahead).

---

## 1. Baseline: follow the line at the best speed for the horizontal wind

An invisible line runs from the start to the goal. The baseline flies along it at the airspeed that
gives the most range for the horizontal wind it measures, as a pilot would into a headwind or with a
tailwind. It ignores vertical wind.

**Symbols in this section**

| Symbol | Meaning | Units |
|---|---|---|
| $k$, $N$ | step in the plan, number of steps ($N = 20$, $\Delta t = 0.5$ s) | - |
| $(x_0,\ z_0)$, $(x_G,\ z_G)$ | start and goal positions | m |
| $z_{line}(x)$, $\gamma_{line}$ | altitude of the line at distance $x$, and its slope angle | m, rad |
| $\bar w_x$ | horizontal wind measured at the plane | m/s |
| $V_{ref}$ | speed reference | m/s |
| $\tilde s_k$ | error from the line at the reference speed, at step $k$ | |
| $Q,\ P$ | weights on the error during the plan and at its end | |
| $\Delta\delta_{t,k},\ \Delta\alpha_k$ | change in throttle and angle of attack from one step to the next | -, rad |
| $r_t,\ r_\alpha$ | weights on those changes | |

**The whole cost**

```math
J = \underbrace{\sum_{k=1}^{N-1} \tilde s_k^\top Q\,\tilde s_k}_{J_{track}}
+ \underbrace{\tilde s_N^\top P\,\tilde s_N}_{J_{terminal}}
+ \underbrace{\sum_{k=0}^{N-1} \big( r_t\,\Delta\delta_{t,k}^2 + r_\alpha\,\Delta\alpha_k^2 \big)}_{J_{smooth}}
```

The parts, one at a time:

### 1.1 The line

```math
z_{line}(x) = z_0 + \underbrace{(x - x_0)}_{\text{distance flown}}\ \underbrace{\frac{z_G - z_0}{x_G - x_0}}_{\text{slope}},
\qquad
\gamma_{line} = \arctan\frac{z_G - z_0}{x_G - x_0}
```

In every test case the start and goal are both at 100 m, so the line is level at 100 m and
$\gamma_{line} = 0$. With a goal higher or lower than the start the line slopes to meet it.

### 1.2 The error it tracks

```math
\tilde s_k = \Big[\underbrace{z_k - z_{line}(x_k)}_{\text{off the line}},\ \ \underbrace{V_k - V_{ref}}_{\text{speed error}},\ \ \underbrace{\gamma_k - \gamma_{line}}_{\text{not along the line}}\Big]
```

Zero means flying along the line at the reference speed. Distance $x$ is not penalized, so the plane
moves forward freely; the goal is reached because the plane always flies forward.

### 1.3 The wind it measures

Every 0.5 s the controller reads the wind at the plane, as an autopilot does from GPS ground velocity
minus air velocity, and uses that reading as it is:

```math
\bar w = w(t)
```

The simulator gives an exact reading (no sensor noise or turbulence yet), so averaging would only add
a delay; a 5 s average was used until 2026-12-10. With a noisy sensor this becomes a filter, ideally a
Kalman filter whose window follows the measured noise ([Section 10](#10-possible-improvements-after-the-current-design-is-tested)).
It does not use the forecast. The baseline uses only the horizontal part $\bar w_x$.

### 1.4 The speed reference

$V_{ref}$ is the airspeed that uses the least battery energy per meter of ground in level flight with
the measured horizontal wind, held constant over the plan:

```math
V_{ref}(\bar w_x) = \arg\min_V \frac{\overbrace{P_b\big(V,\ \delta_t(V)\big)}^{\text{battery power in level flight}}}{\underbrace{V + \bar w_x}_{\text{ground speed}}}
```

It is computed once as a table: 12.3 m/s in still air, 14.8 m/s in a 6 m/s headwind, 11.2 m/s in an
8 m/s tailwind ([`flightlab/model/speed_to_fly.py`](../flightlab/model/speed_to_fly.py), read at
$w_z = 0$). It is kept at least 0.5 m/s above $V_{min}$, because tracking a speed on the minimum-speed
limit made the controller chatter.

### 1.5 Tracking cost

```math
J_{track} = \sum_{k=1}^{N-1} \tilde s_k^\top Q\,\tilde s_k,
\qquad Q = \mathrm{diag}(\underbrace{0.2}_{z},\ \underbrace{50}_{V},\ \underbrace{2000}_{\gamma})
```

Penalizes being off the line or off the reference speed at every step of the plan. The light altitude
weight lets it keep some height gained in rising air; the heavy $\gamma$ weight keeps it flying along
the line.

### 1.6 End cost

```math
J_{terminal} = \tilde s_N^\top P\,\tilde s_N
```

The error at the end of the window, weighted by $P$ from LQR (linear quadratic regulator) on the model
linearized at still-air cruise. It stands in for the cost of the rest of the trip: what it would take
to bring the plane back to the line after the window. $P$ is computed on the earlier model with
$\alpha$ as the input; it only sets the size of the end weight.

### 1.7 Smooth inputs

```math
J_{smooth} = \sum_{k=0}^{N-1} \Big( \underbrace{r_t\,(\delta_{t,k} - \delta_{t,k-1})^2}_{\text{throttle change}}
+ \underbrace{r_\alpha\,(\alpha_{k+1} - \alpha_k)^2}_{\text{angle-of-attack change}} \Big),
\qquad \alpha_k = \theta_k - \gamma_k,\quad r_t = 100,\ r_\alpha = 20000
```

The throttle change is measured from the throttle applied at the last time step, so the new plan
starts smoothly from what the plane is doing now. The angle of attack is part of the state, so its
change is measured between planned states. Without this term a speed-tracking MPC chattered on this
model: in rising air its angle of attack swung between 3° and 10° every step, with the pitch rate on
its limit 17% of the time. The baselines use these weights; the energy MPC uses 4 times $r_\alpha$
(80000), see below.

**Why these values, and why they are not tuned.** The weights stand in for what the model leaves out:
the motor and propeller reach a new throttle at once, the battery has no resistance losses, and the
angle of attack changes with no pitch dynamics or load swings. The simulator leaves out the same
things, so a tuner would only ever push $R$ down (the first tuning run lowered $r_t$ to 60 and the
throttle travel grew three to four times). They are set instead by Bryson's rule,
$r = 1/\Delta u_{max}^2$, from the largest change per step wanted in normal flight:

```math
\frac{dn}{d\alpha} = \frac{C_{L\alpha}\, \tfrac12 \rho V_C^2 S}{m g} \approx 8.5\ \text{per rad} \approx 0.15\ g \text{ per degree}
```

- Angle of attack: about 0.06 $g$ of load-factor change per step, a gentle autopilot's limit that
  stays clear of the short-period pitch motion the model leaves out, gives $\Delta\alpha_{max}$ = 0.4° =
  0.007 rad and $r_\alpha = 1/0.007^2 \approx 20000$.
- Throttle: the motor and speed controller settle in about 0.2 s, so lag does not limit a 0.5 s step,
  and battery resistance costs only about 1% of cruise power. The limit is a design choice for wear,
  noise and not relying on effects the model gets wrong: 0.1 of the range per step, so $r_t = 100$.
  The hard limit of 0.5 per step ([Section 3](#3-constraints-both-controllers)) stays for emergencies.
- Energy MPC: $\Delta\alpha_{max}$ = 0.2° (about 0.03 $g$ per step), so $r_\alpha$ = 80000. With
  20000 it bounced along the edge of the goal cone when its goal-slope reference ran along that edge:
  in rising air with the goal 50 m below, $\gamma$ swung between −3° and −12° every 2 s and the plane
  crossed the cone edge 23 times over the last 600 m. Raising $q_f$ (0.08 to 2) did not change that.
  On 14 flights that reach the cone, 4 times $r_\alpha$ cut cone contacts from 75 to 24 with no energy
  lost (mean saving +8.4% → +8.5%); 16 and 64 times reacted too slowly to gusts (front + lift with
  errors: +12.0% → +4.1%). The tuning and test scores barely moved ([Section 4.3](#43-tuning)).

The state-error weights read the same way: $q_V = 50$ means 0.14 m/s, and $q_\gamma = 2000$ means 1.3°.

### 1.8 Simplest baseline: the strict line at cruise speed

`PitchLineZWArrive` flies the line itself at the still-air best-range speed $V_C$ = 12.35 m/s and
ignores the wind. It uses the same error as [Section 1.2](#12-the-error-it-tracks) with
$V_{ref} = V_C$ and $Q = \mathrm{diag}(2000,\ 50,\ 2000)$, plus a band around the line that costs as
much to leave as a limit ([Section 3](#3-constraints-both-controllers)):

```math
\lvert z_k - z_{line}(x_k) \rvert \le 0.5\ \text{m} + \text{slack}_k
```

It stays within 4 cm of the line in every case. In lift the only way to stay on the line is to cut the
throttle and dive the extra energy off as speed (up to 19 m/s in the thermal), so it wastes the lift;
that is what it is for: the reference with no wind knowledge at all.

**Constraints:** the shared set in [Section 3](#3-constraints-both-controllers).

---

## 2. Energy MPC: choose speed and climb angle from the energy per meter

The baseline holds altitude. In rising air that wastes free height, and in sinking air it pays to
fight the sink. This controller lets the climb angle go free: before each solve it picks the airspeed
and climb angle that cost the least battery energy per meter of ground, counting height gained as
energy saved for later, and then tracks them. A soft funnel around the goal altitude keeps it from
leaving the whole climb or descent to the last few hundred meters.

**Symbols in this section**

| Symbol | Meaning | Units |
|---|---|---|
| $e(V,\gamma)$ | net battery energy per meter of ground at airspeed $V$ and climb angle $\gamma$ | J/m |
| $P_b(V,\gamma)$ | battery power for steady flight at $V$ and $\gamma$ | W |
| $\bar w_x,\ \bar w_z$ | wind measured at the plane ([Section 1.3](#13-the-wind-it-measures)) | m/s |
| $\eta$ | exchange rate: stored joules gained per battery joule spent | - |
| $\eta^*(w_x, w_z)$ | that exchange rate at the best speed for one wind | - |
| $V^*,\ \gamma^*$ | the airspeed and climb angle that minimize $e$ | m/s, rad |
| $\hat s_k$ | error from $(V^*, \gamma^*)$ at step $k$ | |
| $Q_e,\ P_e$ | weights on that error during the plan and at its end | |
| $\gamma_{goal}$ | slope from the plane to the goal, used to break ties | rad |
| $w(x)$ | half-width of the funnel at distance $x$ | m |
| $c_f,\ q_f$ | funnel slope, weight on altitude outside the funnel | -, J/m² |

**The whole cost**

```math
J = \underbrace{\sum_{k=1}^{N-1} \hat s_k^\top Q_e\,\hat s_k}_{J_{track}}
+ \underbrace{\hat s_N^\top P_e\,\hat s_N}_{J_{terminal}}
+ J_{funnel}
+ J_{arrive}
+ J_{smooth}
```

with $J_{smooth}$ as in [Section 1.7](#17-smooth-inputs) and $J_{arrive}$ as in
[Section 3.1](#31-arrival-pull-all-controllers).

### 2.1 Energy per meter

```math
e(V,\gamma) = \frac{\overbrace{P_b(V,\gamma)}^{\text{battery power}} \;-\; \overbrace{\dfrac{m g\,(V\sin\gamma + \bar w_z)}{\eta}}^{\text{battery power the height gained is worth}}}{\underbrace{V\cos\gamma + \bar w_x}_{\text{ground speed}}}
```

The numerator is battery power minus the battery power the height gained is worth. Height comes from
the plane climbing through the air ($V\sin\gamma$) and from the air itself rising ($\bar w_z$). $\gamma$
is the climb angle through the air, as in the state.

$P_b(V,\gamma)$ is tabulated once from steady flight in still air (steady flight in a uniform wind is
the same through the air), over $V$ from 11.1 to 22 m/s in 0.1 m/s steps and $\gamma$ from $-15^\circ$ to
$15^\circ$ in $0.25^\circ$ steps. Points that would need throttle outside $[0, 1]$, an angle of attack
outside its range, or a ground speed below 0.5 m/s are left out.

### 2.2 The exchange rate $\eta$

$\eta$ is a moving average of the exchange rate at the best speed for each measured wind (30 s to
start with; the tuning chose 3 s, $n_\eta$ = 6):

```math
\eta = \frac{1}{n_\eta} \sum_{j=0}^{n_\eta-1} \eta^*\big(w(t - j\Delta t)\big),
\qquad n_\eta = 6 \ (3\ \text{s, tuned})
```

$\eta^*(w_x, w_z)$ is the marginal efficiency $d(TV)/dP_b$ at the speed to fly for that wind
([`experiments/custom/eta.py`](../experiments/custom/eta.py)): about 0.45 in still air, 0.47 in a 6 m/s
headwind, 0.43 in an 8 m/s tailwind, and up to 0.6 in strong rising air (throttle near idle). The
window is long on purpose: $\eta$ is the price of height the plane will spend later, so it should not
chase gusts. A short window would buy height when it looks cheap and sell it when it looks dear.

### 2.3 The references

```math
(V^*,\ \gamma^*) = \arg\min_{V,\ \gamma}\ e(V,\gamma)
```

searched over the table, in two steps. First each climb angle keeps its own best speed,
$V^*(\gamma) = \arg\min_V e(V,\gamma)$. Then, among the climb angles whose best $e$ is within
$\epsilon_e$ of the minimum, the one whose ground path points most nearly at the goal is taken:

```math
\gamma_{goal} = \arctan\frac{\overbrace{z_G - z}^{\text{height still to gain}}}{\underbrace{\max(x_G - x,\ 50\ \text{m})}_{\text{distance still to go}}},
\qquad
\text{tie-break: } \min_\gamma \left\lvert \frac{V^*(\gamma)\sin\gamma + \bar w_z}{V^*(\gamma)\cos\gamma + \bar w_x} - \tan\gamma_{goal} \right\rvert
```

With the goal at the plane's altitude this is the flattest path. Breaking the tie over every
$(V, \gamma)$ pair instead (until 2026-12-11) let the speed reference jump by up to 1.8 m/s between steps:
many pairs give the same ground slope, and a tiny wind change flipped between them; the throttle
followed (three to five times the line baseline's throttle travel). With the two steps, the largest
step in $V^*$ on the same recorded winds is 0.3–0.6 m/s and the throttle travel is close to the
baseline's. Examples with a level goal and the moving-average $\eta$ in a steady wind:

| Wind | $V^*$ | $\gamma^*$ |
|---|---|---|
| still air | 12.3 m/s | 0° |
| 6 m/s headwind | 14.8 m/s | 0° |
| 8 m/s tailwind | 11.2 m/s | 0° |
| 3 m/s rising air | 11.1 m/s | about −4° (the air still carries it up) |
| 3 m/s sinking air | about 20 m/s | about +4° to +6° (gets through the sink fast) |

With only horizontal wind it flies the same speed as the baseline, level.

### 2.4 Tracking and end cost

```math
\hat s_k = \Big[\underbrace{V_k - V^*}_{\text{speed error}},\ \ \underbrace{\gamma_k - \gamma^*}_{\text{climb-angle error}}\Big],
\qquad Q_e = \mathrm{diag}(\underbrace{50}_{V},\ \underbrace{2000}_{\gamma})
```

The same speed and climb-angle weights as the baseline. $P_e$ is from LQR on $[V, \gamma]$ only, on the
same linearized model as the baseline. There is no altitude target to track; altitude is handled by
the funnel below and the goal cone ([Section 3](#3-constraints-both-controllers)).

### 2.5 Soft goal funnel

$e(V,\gamma)$ prices every meter of height at $1/\eta$, so descending always looks like spending
something valuable, even when the goal is lower and the height will have to be lost anyway. Without
help the controller held its altitude and left a 50 m climb or descent to the goal cone, which only
binds in the last 500 m; the steep late dive or climb cost up to 36% against the line baseline. The
funnel is a light penalty on altitude outside a band that narrows toward the goal:

```math
w(x) = \underbrace{r_G/2}_{\text{at the goal}} + \underbrace{c_f\,\max(x_G - x,\ 0)}_{\text{wider further out}}
```

```math
J_{funnel} = q_f \sum_{k=1}^{N} \Big( \underbrace{\max(z_k - z_G - w_k,\ 0)^2}_{\text{above the funnel}} + \underbrace{\max(z_G - z_k - w_k,\ 0)^2}_{\text{below it}} \Big)
```

with $c_f = 0.03$ and $q_f = 2$ J/m². The funnel is ±45.5 m wide at the start, ±23 m halfway and
±15.5 m with 500 m to go. Inside it altitude is free, so the controller still rides lift and sink;
outside it the cost grows with the square of the distance, and since the funnel narrows as the plane
flies on, the pull toward the goal altitude grows with progress. It sits inside the goal cone (slope
0.1, heavy penalty) and reaches about three times further back. The $\max(\cdot, 0)$ is smoothed as in
the cone so the solver sees continuous derivatives.

<details>
<summary><b>Tried and dropped: a pull toward the straight line</b></summary>

Adding the baseline's altitude term, $0.2\,(z_k - z_{line}(x_k))^2$, also spread the climb or descent
over the trip (worst case −2.8% instead of −35.9%), but it charges for every meter of height ridden up
in lift, so it gave up 1–3 points in every lift case with a level goal. Code: `PitchEnergyVGPull`
(`--eta vgz`).

</details>

**Constraints:** the shared set in [Section 3](#3-constraints-both-controllers).

**Tuning knobs.** The values above are the hand-picked starting point. The seven knobs below were
tuned ([Section 4.3](#43-tuning)); the current results use the tuned values. $R$ and the arrival pull
are fixed.

| Knob | Start value | Tuned (run 2, trial 150) | Search range | What it trades |
|---|---|---|---|---|
| $c_f$ | 0.03 | 0.046 | 0.015–0.08 | wider (larger) keeps more lift in mid-route; narrower starts a goal climb or descent sooner |
| $q_f$ | 2 J/m² | 0.080 J/m² | 0.02–20 | how hard the funnel pushes back once outside it |
| $\epsilon_e$ | 0.005 J/m | 0.188 J/m | 0.001–0.2 | tie band: wider makes the goal slope win more often, at a small cost in $e$ |
| $n_\eta$ | 60 (30 s) | 6 (3 s) | 6–240 | how slowly $\eta$ follows the wind |
| $q_V,\ q_\gamma$ ($Q_e$) | 50, 2000 | 68.9, 1169 | 2–200, 500–8000 | how tightly $V^*$ and $\gamma^*$ are tracked |
| $k$ (scale on $P_e$) | 1 | 2.11 | 0.1–3 | the end weight is the Riccati solution for $[V, \gamma]$ ([Section 2.4](#24-tracking-and-end-cost)) on the earlier $\alpha$-input model, so it is only roughly sized for the pitch-rate model; $k\,P_e$ resizes it |
| $r_t,\ r_\alpha$ ($R$) | 100, 80000 | fixed | fixed | [Section 1.7](#17-smooth-inputs) (4 times the baselines' $r_\alpha$) |
| wind window $n$ | 1 (no averaging) | fixed | fixed | [Section 1.3](#13-the-wind-it-measures) |

The tuned values: a very weak funnel, a tie band wide enough that the controller aims at the goal slope
whenever that costs less than about 4% more per meter, and $\eta$ that follows the wind within 3 s.
$\epsilon_e$ and $n_\eta$ ended at the edges of their ranges; $n_\eta$ matters least (2% of the
variation across trials, against 30% for $q_V$ and 19% for $q_f$).

**Known quirk.** When the numerator of $e$ is negative (strong rising air: the plane gains more than it
spends), a smaller ground speed makes $e$ more negative, so the minimum moves to the slowest allowed
speed. In the tests that only sets $V^*$ to 11.1 m/s, but stronger lift would push it to linger.

---

## 3. Constraints (both controllers)

Hard limits on the inputs; state limits apply from step 1, since step 0 is the measured state.

| Constraint | Why |
|---|---|
| $s_{k+1} = f_d(s_k, u_k)$, $\ s_0 = s(t)$ | follow the model from the measured state ([Section 8](#8-predicting-ahead)) |
| $0 \le \delta_{t,k} \le 1$ | throttle range |
| $\lvert q_k\rvert \le 20^\circ$/s | pitch-rate limit ([Section 5](#5-plane-model)) |
| $\lvert\Delta\delta_{t,k}\rvert \le 0.5$ per step | throttle rate limit |
| $-10^\circ \le \theta_k - \gamma_k \le 12^\circ$ | angle of attack in the range where the lift model is valid; avoids stall |
| $V_{min} + 0.3 \le V_k \le V_{max}$ | stall margin and top speed; the 0.3 m/s back-off covers the wind error that carries the real plane past the plan |
| $z_{min} \le z_k \le z_{max}$ | ground clearance and ceiling |
| $\lvert\gamma_k\rvert \le \gamma_{max}$ | gentle climbs and dives |
| $\lvert z_k - z_G\rvert \le r_G/2 + c\,\max(x_G - x_k,\ 0)$ | **goal cone**, $c = 0.1$: the window only sees about 125 m ahead and the plane cannot turn back, so the altitude gap must shrink as the goal gets closer |

The state limits (angle of attack, speed, altitude, climb angle, goal cone) are **soft**: each may
bend by a slack variable that costs $10^4$ per unit (plus its square). This is an exact penalty: when
the limits can be met the slack is zero, and when the wind error has already pushed the plane onto a
limit the solver still returns a plan instead of failing.

A flight ends when the plane comes within $r_G$ of the goal, or as a miss once it is more than $r_G$
past the goal's distance (in this 2D model it cannot turn back).

### 3.1 Arrival pull (all controllers)

Every flight starts in level flight at $V_C$. Near the goal all three controllers are pulled toward the
goal altitude, $V_C$ and level flight over the ground, with the same fixed weights, so they usually end
in the same state and the stored-energy correction in [Section 4](#4-how-a-flight-is-scored) is small:

```math
J_{arrive} = \sum_{k=1}^{N} \Big( \underbrace{50\, \phi_{15}(x_k)\,(z_k - z_G)^2}_{\text{at the goal altitude}}
+ \phi_{40}(x_k) \big( \underbrace{20\,(V_k - V_C)^2}_{\text{at cruise speed}} + \underbrace{20\,\dot z_k^2}_{\text{level}} \big) \Big),
\qquad \phi_L(x) = e^{-((x_G - x)/L)^2}
```

$\dot z_k = (z_k - z_{k-1})/\Delta t$ is the climb rate over the ground, not $\gamma$: holding altitude in
sinking air takes a positive $\gamma$. It is a pull, not a requirement. The X8 has no airbrakes and
sinks only about 1 m/s with the motor off at $V_C$, so in lift stronger than that it can only get down
to the goal by diving and arriving fast (17–21 m/s in the strongest cases). A strict requirement (tried
2026-12-11) made both baselines miss the goal in strong lift, so the altitude weight is the largest and
reaching the goal always comes first. The altitude term also aims the plan at the goal's center, not
the edge of the goal cone, so a forecast error in the last seconds does not carry the plane past a 1 m
goal (it did once, by 2 cm, before this term).

---

## 4. How a flight is scored

The headline number is the **fair energy**: battery energy used, corrected for the stored energy
gained or lost between start and finish.

```math
E_{fair} = \underbrace{E_b}_{\text{battery used}} \;-\; \frac{\overbrace{E_{end} - E_{start}}^{\text{height and speed gained}}}{\underbrace{\eta_{ref}}_{\text{exchange rate}}},
\qquad E = \tfrac12 m V^2 + m g z
```

$\eta_{ref} = 0.45$ is the exchange rate between stored joules and battery joules at still-air
cruise. Without the correction a controller could "save" battery by arriving lower or slower: with the
default 20 m goal radius, 20 m of height is about 660 J, roughly 9% of a 1.5 km trip.

**Conservative version, used for tuning.** The true exchange rate varies (0.43–0.47 across these winds),
so a fixed 0.45 could be gamed by arriving faster or slower than needed. The tuning score splits the
stored-energy change into what the goal requires, which is the same for every controller, and the
surplus, which is priced so that it never pays:

```math
E_{fair} = E_b - \frac{\Delta E_{req}}{0.45} - \frac{\Delta E - \Delta E_{req}}{\eta_{\pm}},
\qquad \Delta E_{req} = m g\,(z_G - z_0) + \tfrac12 m\,(V_C^2 - V_0^2),
\qquad \eta_{\pm} = \begin{cases} 0.50 & \text{surplus} > 0 \\ 0.40 & \text{surplus} < 0 \end{cases}
```

Stored energy gained beyond the goal is credited at less than it cost, and stored energy given up is
charged at more than it saved. On the six custom cases moving the exchange rate from 0.40 to 0.50 moved
the savings by at most 0.4 points, so the controllers were not exploiting it; the rule makes sure the
tuner cannot start. Also reported
for every flight: time, whether it reached the goal, final altitude error, time below $V_{min}$,
throttle travel, solve time, solver failures and the largest slack
([`analysis/metrics.py`](../analysis/metrics.py)). The trip optimum (least energy possible, planned
over the whole route with the true wind, [`experiments/custom/optimum.py`](../experiments/custom/optimum.py))
is drawn as a reference.

### 4.1 Main cases

Thirteen wind cases on a 1500 m route with a **1 m goal radius** and a perfect forecast, flown with the
goal at the start altitude (and, before the tuning, also 50 m above and below it):

| Case | Wind |
|---|---|
| `still_air`, `headwind`, `tailwind` | none, 6 m/s headwind, 8 m/s tailwind |
| `rising_air`, `sinking_air` | 3 m/s thermal or downdraft at 750 m |
| `shear_head6`, `shear_tail6` | 6 m/s headwind or tailwind at 100 m, growing with height |
| `custom_front` | 5 m/s headwind turning to a 6 m/s tailwind at 800 m |
| `custom_front_lift`, `custom_front_late` | the front plus 2 m/s rising air at 500 m or 1100 m |
| `custom_street` | rising and sinking columns, ±2 m/s, at 300/600/900/1200 m |
| `custom_wave` | 3 m/s headwind with a 1.5 m/s lee wave, 500 m long |
| `mixed` | headwind to tailwind at 900 m, shear, rising air at 500 m |

```bash
C="still_air headwind tailwind rising_air sinking_air shear_head6 shear_tail6 custom_front custom_front_lift custom_front_late custom_street custom_wave mixed"
GOAL_R=1 KNOBS=results/tuning/best_knobs.json python -m experiments.main_pair --eta vgf3 $C
```

`GOAL_R` sets the goal radius, `GOAL_DZ` moves the goal up or down, and `KNOBS` flies the energy MPC
with a saved knob set (both baselines then use the instantaneous wind, as in the tuning). `--eta vgf3`
flies all three controllers; `--eta vgf` only the baseline and the energy MPC. Results go to
`results/main_goal1_<knobs>/`, here `results/main_goal1_best_knobs/` (videos `<case>_vgf3.mp4`,
charts `<case>_vgf3_flight.png`, `summary_vgf3.csv`). The runner uses
10 worker processes (`MAX_WORKERS` to change); one batch of 13 cases takes about 4 minutes with videos.

### 4.2 Current results (2026-12-11)

Fair-energy saving against the strict line (positive = uses less), goal at the start altitude, with
the tuned knobs (run 2, trial 150) and $r_\alpha$ = 80000 for the energy MPC. All 39 flights reached
the 1 m goal with no limit breached.

| Case | Strict line [J] | Baseline | Energy MPC | Trip optimum |
|---|---|---|---|---|
| still air | 7655 | 0.0% | 0.0% | 0.0% |
| headwind 6 | 14888 | +7.3% | +7.3% | +7.7% |
| tailwind 8 | 4647 | +1.7% | +1.7% | +1.9% |
| thermal | 5102 | +27.4% | +38.3% | +43.2% |
| downdraft | 12826 | +1.1% | +11.3% | +12.0% |
| shear head 6 | 14888 | +7.3% | +6.6% | +24.2% |
| shear tail 6 | 5152 | +1.2% | +1.1% | +2.9% |
| front | 10158 | +2.7% | +2.7% | +4.4% |
| front + lift at 1100 m | 8868 | +6.6% | +6.9% | +9.9% |
| front + lift at 500 m | 7367 | +4.3% | +22.1% | +26.7% |
| street | 9267 | +11.5% | +23.7% | +28.9% |
| lee wave | 11723 | +10.1% | +23.6% | +29.7% |
| mixed | 7905 | +4.1% | +20.9% | +25.1% |

Against the baseline the energy MPC saves 10–19% wherever there is vertical wind (thermal +15.0%,
downdraft +10.3%, front + lift +18.6%, street +13.8%, wave +15.0%, mixed +17.6%) and ties within 0.8%
elsewhere (worst: shear head 6, −0.8%). It gets 70–93% of the trip optimum's saving over the baseline
except in the headwind shear, where the optimum saves 18% by changing altitude far more than a 10 s
window can see. Videos and charts: `results/main_goal1_best_knobs/` ([Section 4.1](#41-main-cases)).

**Other controllers in the code** (not the main comparison)

| Code | What it is |
|---|---|
| `PitchEnergyVG`, `PitchEnergyVGGoal`, `PitchEnergyVGPull` | the energy MPC with no funnel (ties toward level, or toward the goal slope), and with the line pull instead of the funnel (`--eta vg`, `vgg`, `vgz`) |
| `PitchLineZW` | the line at $V_C$ with the baseline's light altitude weight (drifts up to 15 m in lift); `PitchLineZWArrive` is the strict version |
| `PitchLineWO` | the line at the speed to fly for both measured wind parts, $V_{ref}(\bar w_x, \bar w_z)$, holding altitude |
| `Baseline_zero_wind_optimized`, `Baseline_wind_optimized` | those two on the earlier model ($\alpha$ as the input, actuator lag), tracking the goal altitude |
| `Baseline_forecast_wind_optimized` | $V_{ref}$ from the forecast wind along the predicted path |
| `energy`, `AltitudePriceEnergyMPC`, `RatioEnergyMPC`, `PitchRatio` | the whole-trip energy MPCs tried before 2026-12-09 (see below) |

### 4.3 Tuning

The energy MPC's seven knobs ([Section 2.5](#25-soft-goal-funnel)) are tuned by Bayesian optimization
(Optuna's tree-structured Parzen estimator, TPE), which suits a slow, noisy objective with a handful
of knobs better than a genetic algorithm or gradients. Code:
[`experiments/tuning/`](../experiments/tuning).

**Flight sets** ([`cases.py`](../experiments/tuning/cases.py)). Each flight is `case|dz|seed|L`: wind
case, goal height relative to the start, forecast-error seed (`-` for a perfect forecast) and route
length (wind features stretched with the route). For a goal below the start the plane starts higher
and the goal is at 100 m, so nothing comes near the 20 m floor.

| Set | Flights | What is in it |
|---|---|---|
| tuning | 49 | the 1500 m cases with vertical wind or a goal ±50 m off, thermal strength, position and goal-height variants, 8 flights on 750 m and 3000 m routes (goal slopes about 3% and 6%), and 6 flights with forecast errors (seeds 11–16) |
| test | 69 | 30 random winds on random routes (720–3740 m, goal slope within ±6%, up to ±120 m), 33 tuning flights with forecast errors (seeds 1–3), and 6 level-goal flights with no vertical wind |

The test set is never used for tuning; it checks that the knobs carry over.

**Objective** (lower is better), over the tuning flights, with $s_i$ the conservative fair-energy saving
against the baseline (`PitchLineWX`):

```math
J = -\operatorname{mean}(s_i) + 2\,\operatorname{mean}\big(\max(-s_i,\ 0)\big) + 1 \cdot (\text{fraction not clean})
```

Losses count three times as much as gains. "Clean" means the plane reached the 1 m goal and spent at
most 0.5 s outside a limit or the goal cone; a miss counts as $s_i = -1$. Each trial flies only the
energy MPC (49 flights, about 95 s on 10 cores); the baseline flights are flown once and cached.
Savings against the strict line are reported by `score`, not used in the objective.

```bash
python -m experiments.tuning.tune optimize --trials 160      # resumes from results/tuning/study.db
python -m experiments.tuning.tune score --set test --knobs best
```

**Runs so far**

| Run | Setup | Best (trial) | Tuning set mean / worst | Test set mean / median |
|---|---|---|---|---|
| 1 (80 trials, 2026-12-10) | 43 flights, no forecast errors, $R$ tuned, old tie-break | trial 67 | +7.7% / −10.9% | +3.6% / +0.1% |
| 2 (160 trials, 2026-12-11) | 49 flights, fixed $R$, arrival pull, conservative scoring, new tie-break, wider ranges, seeded with the start values and trial 67 | trial 150 | +8.8% / −1.9% | +4.7% / +1.3% |
| 2, re-scored with $r_\alpha$ = 80000 | same knobs | trial 150 | +8.8% / −2.1% | +4.7% / +1.4% |

Run 1's numbers are re-scored under the current rules. It gained much more on the tuning set than on
the test set (start values: +5.4% and +3.1%), so it partly fit the tuning flights; that and the throttle
chatter from its low $r_t$ led to the changes in run 2.

Run 2 found most of its gain early (best $J$ −0.081 by trial 20, −0.087 at trial 150) and its ten best
trials are nearly identical, so the optimum is a broad plateau. On the test set it beats both earlier
knob sets, mainly on the worst flight:

| Knobs (test set, 69 flights) | Mean | Median | Worst | Losses > 1% | Not clean |
|---|---|---|---|---|---|
| start values | +3.3% | +0.3% | −12.3% | 13 | 0 |
| run 1, trial 67 | +4.5% | +1.3% | −13.1% | 11 | 1 |
| run 2, trial 150 | +4.7% | +1.3% | −5.8% | 12 | 2 |
| run 2, trial 150, $r_\alpha$ = 80000 | +4.7% | +1.4% | −5.9% | 11 | 2 |

The weakest flights are still air and rising air with forecast errors and the goal 50 m off (−2% to
−6%). The two unclean test flights spend 0.6–0.66 s outside the goal cone (limit 0.5 s; 1.64 s before
$r_\alpha$ was raised), and one tuning flight (mixed, seed 12) 0.76 s. Trial 150 was tuned with
$r_\alpha$ = 20000; a run 3 with 80000 could shift the other knobs slightly. The tuned knobs are in
`results/tuning/best_knobs.json`.

<details>
<summary><b>Dropped: whole-trip energy MPC (tried until 2026-12-09)</b></summary>

It minimized the battery energy for the whole trip: energy used in the window, minus a credit for
height and speed gained at the price $1/\eta_{ref}$, plus a price $\lambda$ per meter still to go
(updated after each solve), later scaled by the wind at the window's end altitude, and finally replaced
by the ratio of net energy to progress in the window. It saved up to 11–12% in a thermal, but lost to
the wind-optimized MPC by about 11% in wind that grows with altitude (it climbed into the stronger
headwind), and broke even within 0.3% in still air and uniform wind. Its cost depended on two
guessed exchange rates ($\eta_{ref}$ and $\lambda$) that the 10 s window could not check. Code:
[`flightlab/mpc/energy.py`](../flightlab/mpc/energy.py),
[`experiments/shear/altitude_price.py`](../experiments/shear/altitude_price.py),
[`experiments/ratio_cost.py`](../experiments/ratio_cost.py); findings in [wind_shear.md](wind_shear.md).

</details>

---

## 5. Plane model

**Symbols in this section**

| Symbol | Meaning | Units |
|---|---|---|
| $s = [x,\ z,\ V,\ \gamma,\ \theta]$ | state | |
| $x$ | horizontal distance, toward the goal | m |
| $z$ | altitude | m |
| $V$ | airspeed: speed through the air, not over the ground | m/s |
| $\gamma$ | flight-path angle: direction of motion through the air, up from horizontal | rad |
| $\theta$ | pitch angle: direction the nose points, up from horizontal | rad |
| $u = [\delta_t,\ q]$ | input | |
| $\delta_t$ | throttle, 0 (off) to 1 (full) | - |
| $q$ | pitch rate: how fast the nose turns up | rad/s |
| $\alpha = \theta - \gamma$ | angle of attack: angle between the wing and the oncoming air | rad |
| $w_x,\ w_z$ | horizontal wind (+ = tailwind), vertical wind (+ = rising air) | m/s |
| $a_{w,V},\ a_{w,\gamma}$ | effect of the wind changing, along and across the flight path | m/s² |
| $T,\ L,\ D$ | thrust, lift, drag ([Section 6](#6-forces)) | N |
| $m,\ g$ | mass, gravity | kg, m/s² |

The plane is a point moving in a vertical plane. Position changes with its motion through the air plus
the wind:

```math
\dot x = \underbrace{V\cos\gamma}_{\text{flying forward}} + \underbrace{w_x}_{\text{wind pushes}}
\qquad\qquad
\dot z = \underbrace{V\sin\gamma}_{\text{climbing}} + \underbrace{w_z}_{\text{rising air lifts}}
```

Speed and climb angle change with thrust, drag, lift, gravity, and changing wind:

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

Pitch angle changes with the pitch rate, and the angle of attack is the gap between where the nose
points and where the plane is going:

```math
\dot\theta = \underbrace{q}_{\text{input}},
\qquad
\alpha = \underbrace{\theta}_{\text{nose}} - \underbrace{\gamma}_{\text{path}},
\qquad \lvert q\rvert \le 20^\circ/\text{s}
```

Pitching the nose up raises $\alpha$, which raises lift and bends the path up until $\gamma$ catches
up with $\theta$. That catching up is fast: about 0.15 s at cruise.

The 20°/s limit is a chosen value, not a measured X8 figure: it is far below the elevon rate used in
X8 simulation studies (200°/s) and above the rates the controllers normally use (99% of the time under
8°/s for $\alpha$ on the earlier model).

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
- No pitch moment dynamics: the pitch rate is set directly, as if the plane's own pitch control could
  give any rate up to the limit at once. The 20°/s limit stands in for the moment, inertia and
  elevon limits.
- Flat ground; constant mass, gravity $g$ and air density $\rho$.

---

## 6. Forces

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

## 7. Battery power and energy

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

## 8. Predicting ahead

**Symbols in this section**

| Symbol | Meaning | Units |
|---|---|---|
| $k$ | step index; $s_k$, $u_k$ are the state and input at step $k$ | - |
| $\Delta t$ | time step | s |
| $N$ | number of steps the MPC looks ahead (horizon) | - |
| $f$ | the right-hand side of the five equations of motion, $\dot s = f(s, u)$ | |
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

**Step:** $\Delta t = 0.5$ s, $N = 20$ (10 s, about 125 m at cruise). The input is held for each 0.5 s
step, but the prediction takes **5 RK4 substeps of 0.1 s** per step. With $\alpha = \theta - \gamma$
the climb angle settles in about 0.15 s, and one RK4 step of 0.5 s is unstable for a mode that fast
(the first try flew off within 8 s); 0.1 s substeps follow it accurately. On the earlier model, with
$\alpha$ as the input, one 0.5 s step was stable ([`tools/x8_modes.py`](../tools/x8_modes.py)).

**Why RK4 and not Euler?** Euler's method, $s_{k+1} = s_k + \Delta t\, f(s_k, u_k)$, uses only the slope
at the start of the step. It is cheaper per step but much less accurate, and for an oscillation it
adds energy every step. The plane's slow speed-height oscillation (the phugoid) would grow by about
10% per 0.5 s step with Euler, which is fake energy in a project about energy. Fixing that would need a
much smaller step and many more steps per horizon. RK4 costs four slope evaluations per step but
stays accurate at 0.5 s, and it is what our capstone's NMPC uses.

---

## 9. Simulated plane vs. MPC model

The MPCs plan with the 5-state model above and the forecast wind. The simulated plane uses the same
model with **no actuator lag**: the throttle and pitch rate it is given act at once and are held for
each 0.5 s step, integrated with fine RK4 substeps (0.02 s; the 25 substeps of one step are a single
compiled CasADi call). It differs from the plan only in the wind:
it feels the true wind (forecast with errors). The pitch-rate limit replaces the angle-of-attack lag
used before ($\tau_\alpha$ = 0.3 s, with a throttle lag $\tau_t$ = 0.2 s); the code for that earlier
setup is still in `flightlab.Simulator`.

---

## 10. Possible improvements (after the current design is tested)

Three areas. Within this project we may only do the first part of the first one.

1. **Wind estimator** (the controller no longer knows the wind field).
   - *Estimate and predict from measurements* (our stretch goal). Measure the wind as the ground
     velocity minus the air velocity. Filter out the measurement noise (for example with a Kalman filter)
     and track both the wind and how fast it is changing. Use that to predict the wind over the horizon.
     This is the course's disturbance-estimation idea. Compare three versions of the wind-optimized MPC: true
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
     moments, instead of setting the pitch rate directly.
   - Full 3D kinematics instead of the vertical plane: heading and sideways position, so the plane can
     turn and route around wind.

---

<details>
<summary><b>Numbers (Skywalker X8 and limits)</b></summary>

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
| $\alpha$ range | $-10^\circ$ to $12^\circ$ |
| Pitch rate $q$ | $\pm 20^\circ$/s |
| Throttle change | 0.5 per step |
| $r_G$ | 20 m by default; 1 m in the current tests and the tuning |
| Forecast strength | headwind 6 m/s, tailwind up to about 8 m/s, vertical up to about 3 m/s |
| $\sigma_q$ for scale errors $\varepsilon_x,\ \varepsilon_z$ | 0.2 (20%) each (to be swept) |
| $\sigma_q$ for added errors $e_x,\ e_z$ | 0.5 m/s horizontal, 0.3 m/s vertical (to be swept) |
| $\tau$ (all errors) | 30 s (to be swept) |
| $\Delta t$, $N$ | 0.5 s, 20 (5 RK4 substeps of 0.1 s per step) |
| Actuator lag | none (pitch-rate limit instead) |
| Goal cone slope $c$, $V_{min}$ back-off | 0.1, 0.3 m/s |
| $r_t,\ r_\alpha$ | 100, 20000 (baselines); 100, 80000 (energy MPC) J per unit change squared (Bryson's rule, [Section 1.7](#17-smooth-inputs)) |
| $Q$ on $[z - z_{line}, V - V_{ref}, \gamma - \gamma_{line}]$ (baseline) | 0.2, 50, 2000 J per unit error squared |
| $Q_e$ on $[V - V^*, \gamma - \gamma^*]$ (energy MPC) | 68.9, 1169 J per unit error squared (tuned; start 50, 2000), end weight 2.11 $P_e$ |
| Wind average, $\eta$ average (energy MPC) | none (instantaneous), 3 s (tuned; start 30 s) |
| Arrival pull (all) | 50 on altitude within about 15 m of the goal; 20 on speed and on climb rate within about 40 m |
| Tie band $\epsilon_e$, funnel slope $c_f$, funnel weight $q_f$ (energy MPC) | 0.188 J/m, 0.046, 0.080 J/m² (tuned; start 0.005, 0.03, 2) |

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

- $J_{terminal}$ with $P$ from LQR plays the role of the cost-to-go in the course's receding-horizon
  theory.
- The simulated plane is integrated with fine fixed RK4 substeps (0.02 s, inputs held for each 0.5 s
  MPC step) and feels the true wind, so the MPC's forecast model (0.1 s substeps, forecast wind) is not
  an exact copy of it.
- All controllers share the model, limits, goal cone, $r_t$, arrival pull, measured wind, solver
  settings and start (the energy MPC has 4 times the baselines' $r_\alpha$); they differ in what they track (the line at $V_C$, the line at $V_{ref}(\bar w_x)$, or $V^*$
  and $\gamma^*$ inside the soft goal funnel).
- $R$ is set from physical limits by Bryson's rule, not tuned ([Section 1.7](#17-smooth-inputs)); the
  baseline's $Q$ dates from 2026-12-01 on the earlier model. The energy MPC's own knobs are tuned on a
  flight set separate from the test set ([Section 4.3](#43-tuning)).
- The battery model has no internal resistance and the simulated motor has no lag, so jumpy throttle
  costs nothing in the score; fixing $R$ keeps the tuner from exploiting that.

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
