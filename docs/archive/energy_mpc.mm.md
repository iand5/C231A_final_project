---
title: Energy MPC
markmap:
  initialExpandLevel: 2
  colorFreezeLevel: 2
  maxWidth: 380
  spacingVertical: 8
---

# Energy MPC (earlier design, kept for reference)

## Note
- Earlier whole-trip energy MPC, dropped on 2026-12-09
- Current design: docs/model_and_mpc.md (one folder up)

## What it is for
- Reach the goal using the least battery energy
- Route: start at 100 m and $V_C = 12.35$ m/s, goal 1500 m ahead at 100 m
- Scored by **fair energy** $E_b - \dfrac{\Delta E_{mech}}{0.45}$
  - $E_b$: battery energy used
  - $\Delta E_{mech}$: stored energy gained (height and speed)
  - so arriving lower or slower is not counted as a saving

## How it plans (receding horizon)
- Every $\Delta t = 0.5$ s it solves one optimization (CasADi + IPOPT)
- Plans $N = 20$ steps: a **10 s window**, about 125 m of route
- Flies only the first input, then re-plans from where it is
- Everything after the window is priced, not planned
  - $1/\eta_{ref}$: price of stored energy
  - $\lambda$: price of remaining distance

## Model it plans with
- State $s = [x, z, V, \gamma]$
  - $x$: distance along the route, $z$: altitude
  - $V$: airspeed, $\gamma$: flight-path angle
- Input $u = [\delta_t, \alpha]$
  - $\delta_t$: throttle (0 to 1), $\alpha$: angle of attack
- 2D point-mass Skywalker X8, RK4 steps
- Forecast wind $w(x, z) = [w_x, w_z]$
- Battery power $P_b(V, \delta_t)$ (momentum theory, assumed efficiency 0.6)

## Cost it minimizes
- $J = E_{used} - E_{credit} + \lambda d_N + J_{smooth}$
### $E_{used} = \sum_k P_b(V_k, \delta_{t,k}) \Delta t$
- battery energy spent inside the window
### $E_{credit} = \dfrac{E_N - E_0}{\eta_{ref}}$
- stored energy gained in the window, $E = \tfrac12 m V^2 + m g z$
- divided by $\eta_{ref}$ to turn it back into battery joules
### $\lambda d_N$
- $d_N$: distance from the window's end to the goal
- the cost of the rest of the trip
### $J_{smooth} = \sum_k 100 \Delta\delta_t^2 + 20000 \Delta\alpha^2$
- penalizes input changes from one step to the next

## Price 1: stored energy $1/\eta_{ref}$
- $\eta_{ref}$: battery joules → stored joules exchange rate
- 0.45 = matched value in still air
- Matched value for a wind: marginal efficiency $\dfrac{d(TV)}{dP_b}$ at the speed to fly
  - $T$: thrust, $TV$: power that goes into the airplane
- Sets climb or dive
  - too low: height looks cheap to buy, so it climbs
  - too high: height looks worth spending, so it dives
- Set **once per trip** (Dillon)
  - the trip optimum keeps one value the whole way (a costate)
  - re-pricing every solve buys height in lift, then sells it at a loss

## Price 2: distance $\lambda$ [J/m]
- Starts at $\lambda_0 = 5.11$ J/m (still-air best range)
- Dinkelbach update after each solve
  - $\lambda \leftarrow \dfrac{E_{used} - E_{credit}}{d_0 - d_N}$ of the last plan
  - energy per meter the plan actually achieved
  - kept in $[1, 30]$, frozen once the window reaches the goal
- One number for every remaining meter
  - fine when the wind is the same at every altitude
  - wrong in wind shear: lower is cheaper in a headwind

### New: altitude-aware price
- $\lambda d_N$ becomes $\lambda \dfrac{e^*(w_N)}{e^*(w_0)} d_N$
- $e^*(w) = \min_V \dfrac{P_b(V)}{V + w}$
  - best-speed battery energy per ground meter in wind $w$
  - the speed-to-fly table the WO baseline already uses
- $w_N$: forecast wind at the window's end $(x_N, z_N)$
  - a variable: the solver feels the price fall as $z_N$ drops
- $w_0$: wind at the plane now (fixed before each solve)
- Ratio = 1 when the wind does not change with altitude
  - then it is the controller on `main`
- Example, 4 m/s headwind at 100 m
  - end at 100 m: $7.37$ J/m
  - end at 60 m: $6.31$ J/m, ratio $0.856$
- Results in shear (vs WO)
  - $+16.4\%$ in the 6 m/s headwind (optimum $+19.8\%$)
  - right direction in all 6 fields, beats WO in 4
- Weak points
  - over-steers: 30 m where the optimum stops at 44 m
  - assumes the whole rest of the trip at $z_N$
  - steep first dive; with forecast errors it breaks limits

## Constraints
- Inputs: $0 \le \delta_t \le 1$, $-10^\circ \le \alpha \le 12^\circ$
  - change per step at most $0.5$ throttle and $10^\circ$
- Airspeed $V_{min} + 0.3 \le V \le 28$ m/s, $V_{min} = 10.6$
  - $+0.3$ = speed margin (`V_BACKOFF`), 0.8 suggested
- Altitude $20 \le z \le 300$ m
- Flight-path angle $|\gamma| \le 30^\circ$
- Goal cone $|z - z_G| \le 10 + 0.1 (x_G - x)$
- Progress: $d_N \le d_0 - 25$ m
- Limits are soft: slack at a large cost, so a solve always exists

## Compared against
- ZW: still-air best speed, holds altitude
- WO: best speed for the wind measured over the last 5 s
- FO: best speed for the forecast wind along the plan
- Trip optimum: least energy possible (one solve with the true wind)

## Big picture
- The window is short; the two prices carry everything beyond it
- Prices are trip-level (costates), not local
  - $\eta_{ref}$: one value per trip (Dillon)
  - $\lambda$: must depend on where the window ends (wind shear)
- With the prices right it beats WO
  - rising air $+3.9\%$ (Landon), custom winds $+1.5$ to $+4.4\%$ (Dillon)
  - wind shear up to $+16.4\%$ (Ian)
