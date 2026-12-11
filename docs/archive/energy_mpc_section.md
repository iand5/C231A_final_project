<!-- Section 2 of docs/model_and_mpc.md, removed 2026-12-08. The whole-trip energy MPC was dropped on 2026-12-09; kept for reference. The current design is in docs/model_and_mpc.md. -->

## 2. Energy-aware MPC with the altitude-aware price

It tries to minimize the battery energy for the **whole trip** to the goal. It can only see 10 s
(about 125 m) ahead, so it counts the energy in that window exactly and puts a price on everything
after it: a price for stored energy ($1/\eta_{ref}$) and a price per remaining meter. The second price
depends on the wind where the window ends, so the plan can see that the rest of the trip is cheaper at
another altitude.

**Symbols in this section**

| Symbol | Meaning | Units |
|---|---|---|
| $P_b(V, \delta_t)$ | battery power ([Section 7](#7-battery-power-and-energy)) | W |
| $E = \tfrac12 m V^2 + m g z$ | stored (mechanical) energy: speed and height | J |
| $E_0,\ E_N$ | stored energy now and at the end of the window | J |
| $\eta_{ref}$ | exchange rate: stored joules per battery joule | - |
| $(x_G,\ z_G)$ | goal position | m |
| $d_0,\ d_N$ | distance to the goal now and at the end of the window | m |
| $\lambda$ | price per remaining meter where the plane is now | J/m |
| $e^*(w)$ | battery energy per ground meter at the best speed for horizontal wind $w$, holding altitude | J/m |
| $w_0,\ w_N$ | horizontal forecast wind at the plane now and at the end of the window | m/s |
| $\star$ | value from the previous solution | |

**The whole cost**

```math
J_E = \underbrace{\sum_{k=0}^{N-1} P_b(V_k, \delta_{t,k})\,\Delta t}_{E_{used}}
- \underbrace{\frac{E_N - E_0}{\eta_{ref}}}_{E_{credit}}
+ \underbrace{\lambda\,\frac{e^*(w_N)}{e^*(w_0)}\,d_N}_{\text{rest of the trip}}
+ J_{smooth}
```

The parts, one at a time:

### 2.1 Battery energy used

```math
E_{used} = \sum_{k=0}^{N-1} \underbrace{P_b(V_k, \delta_{t,k})}_{\text{power at step } k}\,\underbrace{\Delta t}_{\text{step}}
```

The battery energy spent inside the window. On its own it would make the plane glide with the motor
off and lose height, which is why the next term exists.

### 2.2 Credit for stored energy

```math
E_{credit} = \frac{\overbrace{E_N - E_0}^{\text{stored energy gained}}}{\underbrace{\eta_{ref}}_{\text{exchange rate}}},
\qquad E = \underbrace{\tfrac12 m V^2}_{\text{speed}} + \underbrace{m g z}_{\text{height}}
```

Height and speed gained are energy the plane can spend later, so they count as a saving; height lost
counts as a cost. Dividing by $\eta_{ref}$ turns stored joules back into the battery joules it would
take to store them, so $1/\eta_{ref}$ is the **price of stored energy**.

- $\eta_{ref} = 0.45$ matches still-air cruise. The matched value in a wind is the marginal efficiency
  $d(TV)/dP_b$ at the speed to fly for that wind.
- It decides climb or dive: too low and height looks cheap to buy, so the plane climbs; too high and
  height looks worth spending, so it dives.
- **One value per trip.** The trip optimum keeps one value the whole way (a costate); re-pricing it
  every solve buys height in rising air and sells it at a loss after ([custom-wind findings](custom_wind.md),
  Dillon). The altitude-aware tests so far used 0.45.

### 2.3 Distance to the goal

```math
d_N = \sqrt{\underbrace{\big(\max(x_G - x_N,\ 0)\big)^2}_{\text{horizontal gap still ahead}} + \underbrace{(z_N - z_G)^2}_{\text{altitude gap}}}
```

Where the window ends, how far is left. The plane cannot hover, so a window that reaches past the goal
must not be pushed to stop there: only the horizontal gap still **ahead** counts. The $\max$ is
replaced by a smooth version (within about 1 m) so the solver can use its derivative.

### 2.4 Price per remaining meter

Updated after each solve to the energy per meter the last plan achieved (Dinkelbach's method):

```math
\lambda \leftarrow \frac{\overbrace{E_{used}^\star - E_{credit}^\star}^{\text{net energy spent}}}{\underbrace{d_0 - d_N^\star}_{\text{distance gained}}}
```

It starts at the still-air best range, 5.1 J/m, and is kept between 1 and 30 J/m. It is frozen once
the window reaches the goal ($d_N^\star$ within $r_G$), because the plan then includes flying past the
goal. $\lambda$ describes flying **where the plane is now**; the next part adjusts it for where the
window ends.

### 2.5 The altitude-aware price ratio

```math
\underbrace{\frac{e^*(w_N)}{e^*(w_0)}}_{\text{cheaper or dearer at the window's end}},
\qquad
e^*(w) = \min_V \frac{\overbrace{P_b(V)}^{\text{battery power to hold altitude}}}{\underbrace{V + w}_{\text{ground speed}}}
```

$e^*$ is the best energy per meter from the baseline's speed-to-fly table ([Section 1.2](#12-the-speed-reference-speed-to-fly)).

- $w_0$ is the forecast wind at the plane, fixed before each solve. $w_N = w_x(x_N, z_N)$ is the forecast
  at the planned end point, so the solver feels the price fall as it moves $z_N$ to where the wind is
  better.
- **Ratio 1:** the wind is the same at both altitudes; the term is the plain $\lambda d_N$. In wind
  that does not change with altitude it is always 1, and this controller is exactly the plain energy MPC.
- **Ratio below 1:** the window ends where the wind is better, so the rest of the trip costs less. In
  a headwind growing to 4 m/s at 100 m, ending at 60 m gives $6.31 / 7.37 = 0.856$.
- **Ratio above 1:** the window ends where the wind is worse; that plan is penalized.
- Without the ratio, every remaining meter costs the same wherever the window ends. In wind shear the
  plain energy MPC then climbs into the stronger headwind and loses to the baseline in all 6 test
  fields; with the ratio it goes the right way and saves up to 16.4% (trip optimum 19.8%).
- It uses only the horizontal wind; rising and sinking air would need $e^*(w_x, w_z)$, which the
  table already supports.

### 2.6 Smooth inputs

The same term and weights as the baseline ([Section 1.5](#15-smooth-inputs)).

### 2.7 Its one extra constraint: keep making progress

```math
d_N \le \max(d_0 - \Delta d_{min},\ r_G/2), \qquad \Delta d_{min} = 25\ \text{m per window}
```

The goal enters the cost only through the price, so this keeps the plane moving even while $\lambda$
catches up; it is relaxed near the end so it never asks for more than reaching the goal. All other
constraints are the shared set in [Section 3](#3-constraints-both-controllers).

### 2.8 Still to test

| Question | Why it matters |
|---|---|
| Does it match the plain energy MPC in still air and uniform wind? | It should, exactly (ratio 1); a check that the new term does nothing there. |
| Rising and sinking air, custom winds | Untested; $e^*$ uses only the horizontal wind so far. |
| Over-steering | In shear it dives to 30 m where the optimum stops at 44 m: the price assumes the whole rest of the trip at the window's end altitude. A price averaged back to the goal altitude is the next try. |
| Altitude and speed margins | With forecast errors its steep first dive breaks the climb-angle limit and one flight sank below 20 m; an altitude margin above $z_{min}$ and the 0.8 m/s speed margin are untested. |
| $\eta_{ref}$ per flight | Tests so far used 0.45; the per-flight value was not better in shear. |

<details>
<summary><b>Open questions for the plain energy MPC (answered case by case in the teammates' findings; they still apply)</b></summary>

| Question | Why it might matter | How we will test it |
|---|---|---|
| Does the $\lambda$ update work? | $\lambda$ estimates the energy for the rest of the trip from recent flying, not from the wind ahead. Too low and the plane may barely make progress; too high and it may rush. It may lag for a few solves after a sudden headwind. | Run the headwind and wind-change cases; plot $\lambda$ over time; compare against a fixed $\lambda$; check how often the minimum-progress constraint is active. |
| How sensitive is it to $\eta_{ref}$? | $\eta_{ref}$ sets how much stored height and speed are worth. Too low may make the plane climb for no reason; too high may make it give up altitude to save battery. | Still-air runs with $\eta_{ref}$ from 0.35 to 0.6: altitude should stay level at the right value. Repeat on a wind case and compare total energy. |
| Is a 10 s window long enough? | The plane only sees about 125 m ahead; wind beyond that only enters through $\lambda$. | Repeat the rising-air case with $N$ = 10, 20, 40 and compare energy and solve time. |
| Does it reach the goal reliably? | The goal only enters through $\lambda d_N$ and the progress constraint. Without the goal cone (below), a plane that climbed in rising air passed the goal too high to recover. | Goal above and below the starting altitude; check the final miss distance. |
| Does the cost match the metric? | The cost prices stored energy with $\eta_{ref}$; the fair energy metric uses the same price, so the two agree. Remaining mismatch: energy the plan spends *after* passing the goal is counted. Emergent behavior seen: near the goal it slows toward $V_{min}$ and arrives at the edge of the goal region. | Compare battery and fair energy; check the final altitude error and the time spent near $V_{min}$. |
| How much forecast error can it handle? | The plan is built on the forecast; the real wind differs by the scale errors $\varepsilon$ and added errors $e$. Savings over the baseline may shrink or vanish as the errors grow. | Sweep the error sizes $\sigma_q$ (and $\tau$), scale and added errors separately, and plot energy saved versus forecast error, for both controllers. |
| Does it stay stable? | It is an *economic* MPC (it minimizes a real quantity, not a distance from a reference), so the standard tracking-MPC stability proof does not apply directly. | Watch for oscillating speed or altitude in the still-air and steady-wind cases. |

</details>

---
