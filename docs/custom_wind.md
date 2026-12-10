# Custom wind: winds that change along the route (findings)

Dillon Alcouffe, 12/6. Branch `dillon/custom`, built on `main` (f84e7e6). No file in `flightlab/` was
changed. Every number comes from `reports/custom/summary.csv` (445 closed-loop flights and 5 trip
optima); the full tables are in [`reports/custom/tables.md`](../reports/custom/tables.md) and the full
report, with the reasoning, is [`reports/custom/report.pdf`](../reports/custom/report.pdf).

## TL;DR

**The question.** Yuki, Eric and Landon each found that the energy MPC wins only when $`\eta_{\text{ref}}`$ is
matched to the wind, and Landon and Eric asked the team whether to set it per flight from the
forecast. In their cases the wind is one kind everywhere, so one matched value exists. In these five
custom winds the wind changes along the route. Is there still one right $`\eta_{\text{ref}}`$, and how should it
be set?

**What I found.**

1. **There is still one right value per trip, and it is not the local wind's.** The trip optimum
   (least energy possible) holds one marginal efficiency for the whole trip, even through a front from
   5 m/s headwind to 6 m/s tailwind and through 2 m/s of rising air (interquartile range 0.450-0.451,
   0.482-0.484 and 0.464 in the three front cases). This is what theory predicts: $`1/\eta_{\text{ref}}`$ is the
   price of stored energy, a costate, and it stays constant along an optimal trip unless a limit is
   active.
2. **So updating $`\eta_{\text{ref}}`$ at every re-plan from the local wind (my new option) is the wrong idea.**
   It beats the current fixed 0.45 in the early-lift, late-lift and wave winds, but it loses to a
   single per-flight value in 4 of 5 winds.
3. **One value per flight is the right shape.** With the trip optimum's value (an oracle) the energy
   MPC beats the measured-wind baseline in all 5 winds (+1.5 to +4.4%) and is within 0.4-8.9% of the
   optimum. A simple average of the matched value along the forecast route gets most of that (+0.6 to
   +4.5%), and is off by up to 0.02 where the average and the trip value differ.
4. **The forecast-wind baseline is a hard opponent in up-and-down air.** In the lift/sink street and
   the lee wave, holding altitude at the speed to fly for the forecast beats every energy MPC except
   the oracle in the street (+3.8% and +4.5% against the measured-wind baseline).
5. **With forecast error, the energy MPCs mostly break the speed limit, not the energy budget.**
   They spend 13-72 s at the planning speed limit (0.3 m/s above $`V_{\min}`$) and dip below $`V_{\min}`$ in 33
   to 37 of 50 flights. **Raising the margin to 0.8 m/s cuts that to 14 of 50, the same as the
   measured-wind baseline,** for about 1-2% of energy with a perfect forecast.
6. **If the route's wind is not known, use 0.47, not 0.45.** With $`\eta_{\text{ref}}`$ fixed at 0.47 the energy MPC is
   never more than 1.7 points behind the best fixed value in any of the five winds (0.45: up to 10.3)
   and averages +2.4% against WO, as much as the per-flight route average. It is tuned on these five
   winds.
7. **A feature forecast in the wrong place is the real risk.** A front 150 m off costs nothing (all
   still +0.2 to +1.1%). A lift/sink street 150 m off costs every forecast user against WO, the
   forecast-wind baseline included (4-30%): an out-of-phase forecast is worse than none.

**What I am asking the team.**

- Set $`\eta_{\text{ref}}`$ once per flight from the forecast (Landon's and Eric's option), not per re-plan. A
  better rule than the route average would be the $`\eta_{\text{ref}}`$ of a quick trip optimum, but that is a solve
  of a few seconds before take-off. With no forecast, use 0.47 instead of 0.45.
- Raise the energy MPC's speed margin (`V_BACKOFF`) from 0.3 to about 0.8 m/s, or count the dips with
  Eric's 2 s tolerance; this is Eric's open "speed margin" question, now with numbers.

![Headline](../reports/custom/figures/headline.png)

## The winds

Same route as every case: start in trim at 100 m and 12.35 m/s, goal 1500 m ahead at 100 m.

| Name | Wind | Matched $`\eta_{\text{ref}}`$ along the route |
|---|---|---|
| `front` | 5 m/s headwind, smooth switch to 6 m/s tailwind at 800 m (80 m wide) | 0.467, then 0.437 |
| `front_lift` | front, plus a 2 m/s rising column at 500 m, in the headwind | 0.467, 0.60 in the column, 0.437 |
| `front_late` | front, plus a 2 m/s rising column at 1100 m, in the tailwind | 0.467, 0.437, 0.60 in the column |
| `street` | columns of +2, -2, +2, -2 m/s at 300, 600, 900, 1200 m | 0.60 to 0.436 and back, twice |
| `wave` | 3 m/s headwind and a lee wave: vertical wind $`1.5\sin(2\pi x/500\,\text{m})\,e^{-(z-100\,\text{m})/150\,\text{m}}`$ (built with `Custom`) | 0.446 to 0.60, three times |

The matched value at a point is Eric's rule: the marginal efficiency $`\partial(TV)/\partial P_b`$ at the speed to
fly for that wind and the throttle that holds altitude there (clipped at 0, motor off; kept in
0.35-0.65). It reproduces Eric's numbers (0.471 headwind 6, 0.433 tailwind 8, 0.495 rising 0.5, 0.440
sinking 0.5; `tests/test_custom.py`).

## The controllers

| Short | Controller |
|---|---|
| ZW | `Baseline_zero_wind_optimized` (still-air best speed, on the straight line from start to goal) |
| WO | `Baseline_wind_optimized` (best speed for the wind measured over the last 5 s); the main opponent |
| FO | `Baseline_forecast_wind_optimized` (best speed for the forecast wind along the plan) |
| $`E_{0.45}`$ | energy MPC on `main`, $`\eta_{\text{ref}}`$ = 0.45 |
| $`E_{\text{flight}}`$ | energy MPC, one $`\eta_{\text{ref}}`$ per flight: the matched value averaged along the forecast route |
| $`E_{\text{replan}}`$ | energy MPC, $`\eta_{\text{ref}}`$ recomputed before every solve: the matched value averaged over the last plan's points |
| $`E_{\text{replan,m}}`$ | $`E_{\text{replan}}`$ with a larger speed margin (m): 0.8 m/s planning margin instead of 0.3 |
| $`E_{\text{oracle}}`$ | energy MPC with the trip optimum's $`\eta_{\text{ref}}`$ (needs the true wind: an upper bound, perfect forecast only) |
| optimum | Landon's trip optimum, adapted to any wind field: least battery energy for the trip, wind known, no lag |

E stands for energy MPC. In the code and in `summary.csv` the names are written E045, Eflight,
Ereplan, Ereplan_m and Eoracle.

$`E_{\text{flight}}`$, $`E_{\text{replan}}`$ and $`E_{\text{oracle}}`$ are `ScheduledEnergyMPC` in [`experiments/custom/eta.py`](../experiments/custom/eta.py):
`EnergyMPC` with $`\eta_{\text{ref}}`$ turned into a solver parameter. With a fixed value it gives the same input as
`EnergyMPC` (tested).

The energy MPC minimises, over a 10 s window of $`N = 20`$ steps,

```math
J_E = E_{\text{used}} - \frac{E_N - E_0}{\eta_{\text{ref}}} + \lambda\, d_N ,
```

so $`1/\eta_{\text{ref}}`$ is the battery price of one joule of stored energy $`E = mgz + \tfrac12 mV^2`$
left at the end of the window, and $`\lambda`$ prices the distance $`d_N`$ still to go.

## 1. Perfect forecast

Fair energy saved against WO (fair energy priced at 0.45 for every flight):

| Wind | FO | $`E_{0.45}`$ | $`E_{\text{flight}}`$ | $`E_{\text{replan}}`$ | $`E_{\text{replan,m}}`$ | $`E_{\text{oracle}}`$ |
|---|---|---|---|---|---|---|
| front | +0.2% | +1.5% | +1.5% | +1.0% | +0.8% | +1.5% |
| front + early lift | +0.4% | **-5.9%** | +4.5% | +2.2% | -0.7% | +4.4% |
| front + late lift | +0.4% | +0.8% | +0.6% | +1.2% | +0.6% | +2.1% |
| lift/sink street | +3.8% | +1.6% | +3.4% | +1.4% | -0.2% | +4.1% |
| lee wave | +4.5% | **-2.9%** | +1.8% | +0.2% | -1.2% | +2.5% |

- **The front alone needs nothing.** Its route average is 0.452 and its trip value 0.451, so 0.45 is
  already right: the headwind wants more than 0.45 and the tailwind less, and they cancel.
- **Lift is where 0.45 fails.** In the early-lift case $`E_{0.45}`$ climbs to 169 m in the column (the optimum
  tops out at 135 m) and spends the rest of the trip coming down the goal cone with the motor off, as
  Landon saw in his column. Any of the matched options avoids that.
- **Why per re-plan loses to per flight.** In a column the local value jumps to 0.60 (height is cheap
  there) and falls back to 0.44-0.47 right after it. So the controller buys height in the column
  because it is cheap and then, one window later, values it less and sells it at a loss: it ends 7-9 m
  off the goal altitude in four winds. The trip optimum instead holds one price for the whole trip (see
  the next table), so it never sells what it just bought.

| Wind | Trip optimum: marginal efficiency (median, IQR) | $`E_{\text{flight}}`$ value (route average) |
|---|---|---|
| front | 0.451 (0.450-0.451) | 0.452 |
| front + early lift | 0.482 (0.482-0.484) | 0.474 |
| front + late lift | 0.464 (0.464-0.464) | 0.481 |
| lift/sink street | 0.473 (0.463-0.480) | 0.491 |
| lee wave | 0.493 (0.451-0.527) | 0.504 |

In the street and the wave the optimum's value spreads more: there its throttle is near zero for part
of the trip (88% motor-on in the wave), a limit is active, and the price may change there.

![Front plus early lift](../reports/custom/figures/profile_front_lift.png)

Profiles for every wind: `reports/custom/figures/profile_*.png`.

## 2. Forecast errors

Drifting errors of kind "both" (scale and added) at 1x and 2x the default size, seeds 1-5, $`	au`$ =
30 s; every controller meets the same errors. All 350 flights reach the goal. A flight fails if a
limit is broken for more than 0.5 s (Landon's and Eric's rule).

| Controller | Fail (> 0.5 s) | Fail (> 2 s) | Lowest airspeed [m/s] | Median time near $`V_{\min}`$ [s] |
|---|---|---|---|---|
| ZW | 0 / 50 | 0 | 10.91 | 0 |
| WO | 14 / 50 | 8 | 9.77 | 11 |
| FO | 19 / 50 | 9 | 9.74 | 13 |
| $`E_{0.45}`$ | 36 / 50 | 18 | 9.57 | 23 |
| $`E_{\text{flight}}`$ | 37 / 50 | 19 | 9.56 | 30 |
| $`E_{\text{replan}}`$ | 33 / 50 | 19 | 9.54 | 24 |
| **$`E_{\text{replan,m}}`$** | **14 / 50** | **7** | **10.03** | **1** |

149 of the 153 failed flights (all controllers, 1x and 2x) spend more than 0.5 s below 10.6 m/s; the
other 4 break the goal cone or the flight-path-angle limit. The energy MPCs fly at the planning limit (10.9 m/s) wherever the air is rising
or the wind is behind, which is most of these routes, and a drifting error of 0.3-0.5 m/s pushes the
real plane under $`V_{\min}`$. With 0.8 m/s of margin the median time near $`V_{\min}`$ drops from 24 s to 1 s.

Savings over clean pairs at the default (1x) error size, against WO:

![Forecast errors](../reports/custom/figures/forecast_errors.png)

- With the 0.8 m/s margin all 25 flights at 1x are clean and the energy MPC is ahead of WO in the
  three front winds (+3.3%, +4.3%, +2.5%) and level with it in the street and the wave (-1.5%, -0.1%).
  Against FO it is level or behind (+0.3 to -7.6%).
- At 2x every forecast user fails most flights, WO included (front: WO 3/5, FO 4/5); too few clean
  pairs to compare energy. See `tables.md`.

## 3. Features forecast in the wrong place

The controller's forecast has the front, the columns or the wave shifted 150 m earlier or later than
the real wind (perfect forecast otherwise). Saving against WO, which uses no forecast:

| Wind | Shift | FO | $`E_{0.45}`$ | $`E_{\text{flight}}`$ | $`E_{\text{replan}}`$ | $`E_{\text{replan,m}}`$ |
|---|---|---|---|---|---|---|
| front | -150 m | +0.5% | +1.1% | +1.1% | +0.6% | +0.7% |
| front | +150 m | -0.9% | +0.7% | +0.7% | +0.3% | +0.2% |
| front + early lift | -150 m | -6.2% | -0.4% | +7.1% | +2.9% | +0.7% |
| front + early lift | +150 m | -6.7% | -20.0% | -12.0% | -13.9% | -13.9% |
| lift/sink street | -150 m | -19.6% | -4.5% | -5.5% | -8.0% | -9.5% |
| lift/sink street | +150 m | -23.0% | -25.9% | -28.2% | -30.2% | -27.6% |

A column forecast later than it really is costs 12-20%: the plane meets the real lift unprepared and
then slows and climbs for lift that is not there. In the street, a 150 m shift puts the forecast
almost exactly out of phase (lift forecast over sink); every controller that trusts the forecast loses
5-30%. This matches Landon's finding (13% for a 200 m error in sinking air) and is the weakest point of
any forecast-based controller here.

## 4. When the route's wind is not known: one fixed value

Each wind flown with $`\eta_{\text{ref}}`$ fixed at 0.46 to 0.50 (perfect forecast otherwise; 25 more flights, all
clean). Saving against WO; 0.45 is $`E_{0.45}`$:

| Wind | Trip value | 0.45 | 0.46 | 0.47 | 0.48 | 0.49 | 0.50 |
|---|---|---|---|---|---|---|---|
| front | 0.451 | **+1.5%** | +1.2% | -0.2% | -1.6% | -2.9% | -4.3% |
| front + early lift | 0.482 | -5.9% | +0.9% | +4.1% | **+4.4%** | +3.8% | +2.7% |
| front + late lift | 0.464 | +0.8% | **+2.1%** | +1.9% | +0.8% | -0.9% | -2.5% |
| lift/sink street | 0.473 | +1.6% | +3.3% | **+4.1%** | **+4.1%** | +3.5% | +2.8% |
| lee wave | 0.493 | -2.9% | +0.9% | +2.3% | **+2.8%** | +2.6% | +2.1% |
| worst, points behind the best value | | 10.3 | 3.5 | **1.7** | 3.1 | 4.5 | 5.8 |

- **0.47 is the best single value**: never more than 1.7 points behind the best fixed value, mean
  +2.4% against WO (0.45: -1.0%, and $`E_{\text{flight}}`$'s route average also +2.4%).
- The trip value predicts the best fixed value in 4 of 5 winds; the wave (motor off for part of the
  optimum) wants 0.48 rather than its 0.493.
- Below the trip value the plane arrives high in the goal cone (up to +11.6 m), above it low (down to
  -11.2 m).
- 0.47 is tuned on the same five winds it is scored on, with a perfect forecast.

## 5. The open questions, for winds that change along the route

| Question | Answer here |
|---|---|
| Does the $`\lambda`$ update work? | Not tested separately (same update as `main`). Mean $`\lambda`$ 5.0-6.9 J/m across the winds. |
| How sensitive is it to $`\eta_{\text{ref}}`$? | Very, as in every case. One value per trip is right (the optimum holds one); a value updated from the local wind is not. 0.45 costs up to 10 points in lift. |
| Is a 10 s window long enough? | Not tested (Landon: $`N = 20`$ is best for a column). Per-re-plan $`\eta_{\text{ref}}`$ uses only the window, and loses to the per-flight value that sees the whole route. |
| Does it reach the goal reliably? | Yes: 445 of 445 closed-loop flights. $`E_{0.45}`$ arrives at the cone edge (+11 m) in the lift winds; the oracle within 4.3 m. |
| Does the cost match the metric? | Only when $`\eta_{\text{ref}}`$ is near the trip value (the metric prices stored energy at 0.45). |
| How much forecast error can it handle? | Energy: at 1x, with the 0.8 m/s margin, ahead of WO or level. Limits: not without a larger speed margin. Feature position: 150 m off in a street is worse than no forecast. |
| Does it stay stable? | No oscillation seen in the profiles. Worst solve 0.9-1.3 s against the 0.5 s step (6-12 flights per energy MPC, near the goal, as in Yuki's report); 3 solver failures in 50 $`E_{\text{flight}}`$ flights. |

## 6. Not done

- Per-flight $`\eta_{\text{ref}}`$ from a quick trip optimum (instead of the route average) is not implemented.
- Horizon, $`\lambda`$ and Yuki's terminal options are not tested on these winds.
- Fair energy is priced at 0.45 for every flight, as in the other studies.

## 7. How to rerun

    pip install -e .
    python -m pytest tests/test_custom.py                 # 14 checks, a few seconds
    python -m experiments.custom.study --workers 16       # 425 flights and optima, about 10 min
    python -m experiments.custom.figures                  # figures and tables.md

Flights are cached in `results/custom/runs/` (not in git).

| File | What |
|---|---|
| `experiments/custom/fields.py` | the five winds, with a `shift` for misplaced forecasts |
| `experiments/custom/eta.py` | matched $`\eta_{\text{ref}}`$, and `ScheduledEnergyMPC` (fixed / flight / replan) |
| `experiments/custom/optimum.py` | the trip optimum for any wind (adapted from Landon's PR #4) |
| `experiments/custom/study.py` | the flights, metrics and `summary.csv` |
| `experiments/custom/figures.py` | figures and `tables.md` |
