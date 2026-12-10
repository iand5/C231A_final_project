# Rising and sinking air (cases 4 and 5): findings

Landon Krivanec, 12/4. Branch `landon/rising-sinking-air`, built on `main` (f84e7e6).

*Updated 12/9 (Dillon): the zero-wind baseline (ZW) now follows the straight line from start to goal
(branch `dillon/zero-wind-line`). Its 148 flights were flown again and every ZW number below is new;
the other 417 flights are unchanged.*

The wind is one smooth column of vertical wind, 3 m/s at its centre (x = 750 m) and 100 m wide, on
the 1500 m route. This note says what the three controllers do in it and answers the open questions
of [`model_and_mpc.md`](model_and_mpc.md) for a wind that is in one place, not everywhere. Every
number comes from `reports/rising_sinking_air/summary.csv` (565 flights; how to rebuild them is at
the end).

## TL;DR

**What I did.** I flew the three controllers from `main` through a rising and a sinking column of
air (565 simulated flights) and answered the seven open questions of `model_and_mpc.md` for this
wind. I also added a benchmark, the **trip optimum**: the least battery energy any controller could
use on the same trip. No file in `flightlab/` was changed.

**What I found.**

1. **Rising air, as designed, the energy MPC loses.** It uses 11.9% more fair energy than the
   measured-wind baseline (3564 J against 3184 J). It climbs too high in the column and wastes the
   height coming down.
2. **Sinking air is a tie.** The energy MPC and the measured-wind baseline are within 0.1% of each
   other and within 2% of the trip optimum.
3. **The cause is `eta_ref`, not the horizon.** 0.45 is right only in still air. The trip optimum
   runs at 0.506 in this rising air and 0.440 in this sinking air.
4. **With `eta_ref` set to that value the energy MPC wins in rising air:** 3.9% better than the
   measured-wind baseline with a perfect forecast, and better in 38 of 45 flights with forecast
   errors (9 of 45 at 0.45).
5. **A longer horizon does not help here.** N = 40 and 60 are worse than N = 20.
6. **The weak point is a column forecast in the wrong place.** In sinking air a 200 m position error
   costs 13% against the baseline.

**What I am asking the team.** Agree whether to set `eta_ref` per flight from the forecast
(Section 4, item 1). It is not implemented.

**Where to look.**

| If you want | Go to |
|---|---|
| The numbers in one table | Summary, just below |
| Why the energy MPC behaves this way | Section 1 |
| The `eta_ref` result for every wind flown | Section 2 |
| The seven open questions, one line each | Section 3 |
| What is not fixed or not tested | Section 4, item 4 |
| How to rerun it | Section 5 |

## Summary

| Perfect forecast, fair energy [J] | Rising air | Sinking air |
|---|---|---|
| Trip optimum (least possible, see below) | 2804 | 11186 |
| Baseline, measured-wind speed (WO) | 3184 | 11400 |
| Baseline, still-air speed (ZW) | 4131 | 12468 |
| Energy MPC, `eta_ref` = 0.45 (current) | 3564 | 11391 |
| Energy MPC, `eta_ref` matched to the wind (0.506 / 0.440) | **3059** | **11373** |

- **Rising air, as designed:** the energy MPC uses 11.9% more fair energy than WO and is 13.7%
  better than ZW. It climbs to 163 m, 39 m higher than the optimum, and is then forced down the goal
  cone at up to 16.4 m/s with the motor off.
- **Sinking air, as designed:** the energy MPC ties WO (0.08% better) and beats ZW by 8.6%. Both are
  within 1.9% of the optimum, so there is little left to gain.
- **The cause is `eta_ref`, not the horizon.** The energy MPC holds the throttle where one more
  battery joule buys `eta_ref` joules of stored energy. The trip optimum does the same thing, but at
  the value that suits the whole trip: 0.506 in this rising air and 0.440 in this sinking air, not 0.45.
- **With `eta_ref` matched, the energy MPC beats WO in rising air** by 3.9% with a perfect forecast,
  and in 38 of 45 flights with forecast errors (`eta_ref` = 0.50). At 0.45 it wins 9 of 45.
- **A longer horizon does not help here.** N = 40 and 60 are worse than N = 20 in rising air, at
  0.45 and at 0.50.
- **A column in the wrong place costs the energy MPC more than drifting errors do.** In sinking air a
  forecast column 200 m too far along the route costs 13% against WO.

## What was run

- **Cases.** Rising and sinking columns of 3 m/s (also 1 and 2 m/s), width 100 m (also 50 and
  200 m), centre at 750 m (also 300 and 1200 m), goal at the start altitude (also 50 m above and
  below). Start in trim at 100 m and 12.35 m/s. Actuator lag on unless stated.
- **Three controllers**: `Baseline_zero_wind_optimized` (ZW, the straight-line version of
  `dillon/zero-wind-line`), and `Baseline_wind_optimized` (WO) and `energy` from `main`, unchanged.
- **Trip optimum** (new, `trip_optimum` in `experiments/bump_study.py`). One open-loop problem over
  the whole trip with the wind known: least battery energy from trim at the start to level flight at
  cruise speed 20 m before the goal, with the limits of the MPCs. Start and end store the same
  energy, so battery and fair energy are the same number. It has no actuator lag and no forecast
  error, so it is a lower bound for the model, not a controller. Check: in still air it returns
  level cruise at 5.11 J/m (`tests/test_bump_study.py`).
- **Fair energy** as in `analysis/metrics.py`, priced at 0.45 for every flight, whatever `eta_ref`
  the controller used.
- **A flight fails** if it misses the goal or is outside a limit for more than 0.5 s. The goal cone
  counts only beyond 1 m: both MPCs hold it as a soft limit, and a plane following its edge with
  actuator lag sits up to 0.6 m outside it. Every one of the 547 closed-loop flights reached the goal.
- **Forecast errors:** the drifting errors of `flightlab/wind/errors.py` (scale, added, both; sizes
  0.5, 1 and 2 times the default; seeds 1-5; correlation time 30 s, and 10 and 90 s for both errors at
  the default size), and a **misplaced column**: the controller's forecast
  has the column shifted by 50, 100 or 200 m, or has a column that is not there, or has none when
  there is one.

## 1. What the controllers do, and why

![Rising air](../reports/rising_sinking_air/figures/headline_rising.png)

**Rising air.** The optimum does three things the energy MPC does not:

1. It flies the whole trip at a low, nearly constant throttle (about 0.09, against 0.185 in cruise).
2. It pays for that by descending 22 m before the column, to 78 m.
3. It takes the height back inside the column at the minimum planning speed (10.9 m/s) and tops out
   at 124 m, low enough to glide to the goal without running into the goal cone.

The energy MPC (`eta_ref` = 0.45) keeps cruise throttle up to the column, then raises it to 0.25 and
speeds up to 15.1 m/s on the way in. It flies the column at the speed limit like the optimum, but
with the throttle still at 0.13 to 0.17. It leaves at 163 m, on the edge of the goal cone, and
follows the cone down with the motor off, reaching 16.4 m/s. Up to x = 900 m it has used the same
fair energy as WO (289 J against 284 J); the whole 380 J gap opens on the way down, flown at
5.65 J/m against 5.0 J/m for WO and 4.71 J/m for the optimum.

**Sinking air.** The optimum climbs 5 m before the column, crosses it at 19.7 m/s and loses 15 m.
The energy MPC slows to 11.1 m/s before the column, crosses it at 21.6 m/s, loses 28 m and stays low,
arriving 10.5 m under the goal altitude. WO holds altitude and flies the speed to fly. All three end
within 1.9% of the optimum.

![Sinking air](../reports/rising_sinking_air/figures/headline_sinking.png)

**Why: the energy MPC holds a marginal efficiency, not an altitude.** The marginal efficiency of the
propulsion, d(thrust power)/d(battery power), falls as the throttle rises: 0.6 with the motor off,
0.449 at still-air cruise. The cost credits a joule of stored energy with 1/`eta_ref` battery joules,
so the plan adds throttle until the marginal efficiency has fallen to `eta_ref`. The figure shows the
energy MPC sitting on its `eta_ref` wherever it is free to.

![Marginal efficiency](../reports/rising_sinking_air/figures/marginal_efficiency.png)

The trip optimum also holds a nearly constant marginal efficiency (5th to 95th percentile 0.500 to
0.519 in rising air, 0.430 to 0.458 in sinking air). Its level is set by the whole trip: free height
from the column means less thrust is needed in total, so the throttle is lower and the marginal
efficiency higher.

| Wind | Marginal efficiency of the trip optimum |
|---|---|
| Still air (cruise) | 0.449 |
| Rising 1 / 2 / 3 m/s | 0.461 / 0.480 / 0.506 |
| Rising 3 m/s, width 50 m / 200 m | 0.472 / 0.600 (motor off all the way) |
| Rising 3 m/s, goal 50 m higher | 0.456 |
| Sinking 1 / 2 / 3 m/s | 0.445 / 0.442 / 0.440 |
| Sinking 3 m/s, goal 50 m higher / lower | 0.421 / 0.465 |

So 0.45 is right only when the wind gives or takes nothing over the trip. In rising air it is too
low: the energy MPC buys height with the battery inside the column (the "paid climb" of the
uniform-wind report), ends up higher than it can use, and loses the surplus to drag on the way down.

## 2. `eta_ref` matched to the wind

![eta_ref sweep](../reports/rising_sinking_air/figures/eta_ref.png)

The best `eta_ref` in the sweep is 0.50 in rising air (3048 J) and 0.44 in sinking air (11373 J),
which are the marginal efficiencies of the two trip optima. The cost of a wrong value is not
symmetric: too low is much worse than too high (0.40 gives 6870 J in rising air, 0.60 gives 3586 J).

![Matched eta_ref in rising air](../reports/rising_sinking_air/figures/matched_rising.png)

With `eta_ref` = 0.506 the energy MPC flies close to the optimum's path with a 10 s window: it starts
descending at once, reaches 78 m before the column, tops out at 125 m and arrives 3.3 m high. It
does not know the column is coming. A higher `eta_ref` means a lower throttle, the plane sinks, and
the column arrives before the goal cone does.

Every wind flown, with `eta_ref` set to the value in the table above (fair energy above the trip
optimum, lower is better):

![All winds](../reports/rising_sinking_air/figures/shape.png)

| Rising air, fair energy [J] | Optimum | WO | Energy, 0.45 | Energy, matched |
|---|---|---|---|---|
| 1 m/s | 5949 | 6024 | 6022 | 5974 |
| 2 m/s | 4342 | 4575 | 4651 | 4443 |
| 3 m/s | 2804 | 3184 | 3564 | 3059 |
| 3 m/s, width 50 m | 5116 | 5332 | 5494 | 5345 |
| 3 m/s, width 200 m | 0 | 3640 (fails) | 2200 | −1211 |
| 3 m/s, centre 300 m | 2809 | 3192 | 3518 | 3067 |
| 3 m/s, centre 1200 m | 2815 | 4850 (fails) | 4621 | 3060 |
| 3 m/s, goal 50 m higher | 2579 | 3913 | 2973 | 2934 |

- Matched, the energy MPC beats WO in seven of the eight rising cases and is 14 J behind in the
  eighth (width 50 m). In sinking air matched and 0.45 are within 0.7% of each other everywhere.
- **Width 200 m:** the optimum needs no battery at all. The matched energy MPC scores below it
  because it arrives 11.4 m high and the optimum's end state is pinned to the goal altitude.
- **Width 200 m and centre 1200 m:** WO fails. It is carried out of the goal cone by up to 8.5 m
  and exceeds the 30° flight-path limit for 5.7 to 17.5 s. ZW and the energy MPC stay inside.
- **Goal 50 m below, rising air:** the energy MPC at 0.45 uses 6046 J against 3667 J for WO, the
  worst result of the study. It climbs to 133 m and then has 83 m to lose. The trip optimum for this
  case did not converge, so there is no matched flight.

## 3. The open questions, for a column of vertical wind

| # | Question | Answer here |
|---|---|---|
| 1 | Does the λ update work? | Yes, and it matters here. Holding λ at 5.11 J/m costs 10.6% (rising) and 5.2% (sinking). |
| 2 | Sensitivity to `eta_ref` | The largest lever. Section 2. |
| 3 | Is 10 s enough? | Yes. Longer windows are worse in rising air and N = 40 and 60 overrun the 500 ms step. |
| 4 | Reaches the goal? | Always (547 of 547). At 0.45 it arrives on the edge of the goal region. |
| 5 | Cost matches metric? | Not in rising air at 0.45: battery 4824 J, fair 3564 J. Matched: 3176 J and 3059 J. |
| 6 | How much forecast error? | Rising: loses to WO at 0.45, wins at 0.50. Sinking: level with WO. A misplaced column and slowly drifting errors (τ = 90 s) are the weak points. |
| 7 | Stable? | Yes. One small ripple while following the cone edge. |

**Q1, λ.** λ follows the wind: it falls to its floor of 1 J/m between x = 510 and 880 m in rising
air and peaks at 16.9 J/m in sinking air. With λ held at 5.11 the fair energy is 3943 J (rising) and
11983 J (sinking), against 3564 and 11391 J updated. The minimum-progress limit was active in 1 to 3
solves per flight. In rising air λ sits on its floor, so the floor value is a tuning choice that was
not tested.

**Q3, horizon.**

![Horizon](../reports/rising_sinking_air/figures/horizon.png)

| Fair energy [J] | N = 10 | N = 20 | N = 40 | N = 60 |
|---|---|---|---|---|
| Rising, `eta_ref` = 0.45 | 3868 | 3564 | 3753 | 3804 |
| Rising, `eta_ref` = 0.50 | | 3048 | 3251 | 3304 |
| Sinking, `eta_ref` = 0.45 | 11278 | 11391 | 11349 | 11394 |

With N = 40 and 60 the plane does dip before the column (to 97 and 95 m), but it still climbs to
161 to 162 m. The window sees the column sooner; it does not change what `eta_ref` asks for. The
uniform-wind report found N = 40 much better in steady rising air, so this depends on the wind. Why
the longer windows are worse here was not tested. The time within 0.5 m/s of V_min grows with the
window (26, 35 and 46 s for N = 20, 40, 60), which Yuki's still-air report also found.

Solve time of the energy MPC (`eta_ref` = 0.45), each flight flown alone on a laptop, first solve of
the flight left out:

| Solve time [ms] | N = 10 | N = 20 | N = 40 | N = 60 |
|---|---|---|---|---|
| Rising, mean / worst | 23 / 116 | 36 / 170 | 87 / 553 | 191 / 1614 |
| Rising, solves longer than the 500 ms step | 0 | 0 | 2 of 226 | 17 of 225 |
| Sinking, mean / worst | 17 / 221 | 27 / 48 | 50 / 113 | 91 / 493 |
| Sinking, solves longer than the 500 ms step | 0 | 0 | 0 | 0 |

N = 20 solves in under a tenth of the control step on average and never overruns it. N = 40 and 60
overrun the step in rising air, so a longer window costs real-time margin and buys no energy here.
The simulation does not model the delay: the input is applied at once however long the solve took.

**Q4, goal.** Final altitude error of the energy MPC at 0.45: +11.3 m (rising), −10.5 m (sinking).
Matched: +3.3 m and +1.4 m. With the goal 50 m higher the energy MPC is far ahead in both winds
(rising 2973 J against 3913 J for WO; sinking 11637 J against 12138 J), because WO climbs
at once at high throttle (ZW follows the straight line to the goal: 3832 J and 12865 J). Goal 50 m lower: sinking 11429 J against 11703 J; rising is the 6046 J
flight above.

**Q6, drifting forecast errors.** Rising air, fair energy minus WO's in the same wind, per seed
(below zero: the energy MPC used less; the axis is logarithmic beyond ±500 J):

![Rising air with forecast errors](../reports/rising_sinking_air/figures/errors_rising_tuned.png)

| Rising air, 45 error flights each | Mean fair energy [J] | Uses less than WO in | Failed |
|---|---|---|---|
| WO | 4022 | | 4 |
| ZW | 4717 | 4 of 45 | 0 |
| Energy, `eta_ref` = 0.45 | 4289 | 9 of 45 | 8 |
| Energy, `eta_ref` = 0.50 | 3650 | 38 of 45 | 8 |

Percent savings are not used for rising air: the baselines' fair energy is small (81 J for WO in
one flight), so a percentage can be any size. All 16 failures of the energy MPC are at twice the
default error size: up to 2.9 s below V_min or up to 2.1 m outside the cone. Five seeds per cell is
few; the largest gaps in the figure are single seeds.

Sinking air: against ZW the saving stays at 8 to 11% for every error kind and size. Against WO it is
between −0.6% and +1.0%, except −4.1% for both errors at twice the default (3 clean pairs). The
energy MPC fails 3 of 45 flights, the baselines none.

**Q6, how fast the errors drift (τ).** Both errors at the default size, seeds 1-5, with the
correlation time at 10, 30 and 90 s. A flight lasts about 120 s, so at 90 s an error is nearly a
constant offset for the whole flight, and at 10 s it changes several times inside one 10 s window.

| Mean fair energy [J], 5 seeds | τ = 10 s | τ = 30 s | τ = 90 s |
|---|---|---|---|
| Rising: WO | 3619 | 4095 | 4802 |
| Rising: ZW | 4316 | 4794 | 5597 |
| Rising: energy, `eta_ref` = 0.45 | 3937 | 4297 | 5187 |
| Rising: energy, `eta_ref` = 0.50 | 3118 | 3652 | 4820 |
| Rising: energy 0.50 uses less than WO in | 5 of 5 | 5 of 5 | 2 of 5 |
| Sinking: WO | 12112 | 12606 | 12843 |
| Sinking: ZW | 13317 | 13930 | 14382 |
| Sinking: energy, `eta_ref` = 0.45 | 11987 | 12668 | 13308 |
| Sinking: energy saved against WO | +1.0% | −0.5% | −1.7% (4 clean pairs) |

- **Slow errors are the hard ones.** Every controller uses more energy as τ grows, and the energy
  MPC loses its edge: at 90 s the energy MPC at 0.50 is level with WO in rising air (18 J more on
  average) and the one at 0.45 is 3.6% behind WO in sinking air on average (465 J).
- **Fast errors favour the energy MPC.** At 10 s it is 1.0% ahead of WO in sinking air (4 of 5
  seeds) and, at 0.50, 500 J ahead in rising air.
- The likely reason, not tested: WO measures the wind and averages it over 5 s, so it follows a slow
  error and cannot follow a fast one. The energy MPC plans on the forecast and never learns the
  error at all.
- Three of the 70 flights fail (one WO, two energy MPC), with up to 1.6 s below V_min or up to
  3.6 m outside the cone. The same seed gives a different error history at each τ, so the columns are
  not the same winds stretched in time.

![Sinking air with forecast errors](../reports/rising_sinking_air/figures/errors_sinking.png)

**Q6, a column in the wrong place.** Positive shift: the forecast column is further along the route
than the real one.

![Misplaced column](../reports/rising_sinking_air/figures/mismatch.png)

| Fair energy [J], energy 0.45 / WO | −200 m | −100 m | 0 | +100 m | +200 m | Forecast only | Real only |
|---|---|---|---|---|---|---|---|
| Rising | 3393 / 3099 | 3410 / 3155 | 3564 / 3184 | 3774 / 3142 | 3896 / 3107 | 7656 / 7683 | 3695 / 3138 |
| Sinking | 11906 / 11346 | 11374 / 11375 | 11391 / 11400 | 12063 / 11392 | 12875 / 11360 | 8342 / 7668 | 12363 / 11313 |

- **Sinking air is the sensitive one.** Meeting the column 200 m before the forecast says costs the
  energy MPC 13% against WO: it slows down for a column that has already arrived. A sinking column
  that is forecast but not there costs 8.8%, and one that is there but not forecast 9.3%.
- **Rising air at 0.50** (four cases flown): −100 m 2861 J, +100 m 3385 J, real only 3107 J, forecast
  only 7958 J, against 3155, 3142, 3138 and 7683 J for WO. A high `eta_ref` set for a column that is
  not there costs 3.6%: the plane sells height and nothing gives it back.
- WO changes by up to 3% with the shift and ZW by up to 8%. They do not use the forecast for their speed
  reference, but their prediction model contains the forecast wind (`MPCBase`), so "the baselines
  use no forecast" in `SCOPE.md` is not quite true.

**Q7, stability.** No growing oscillation in any flight. Without actuator lag the results are the
same (rising 3540 J against 3564 J; sinking 11379 J against 11391 J). While the energy MPC follows the
cone edge down (x > 1000 m, rising, 0.45) the angle of attack ripples by 0.19° (standard deviation)
with lag and 0.01° without: the soft cone limit and the unmodelled lag interact. Matched, 0.10°.

**Solver.** 19 failed solves in 547 flights. The flights in `summary.csv` ran ten at a time, which
inflates their solve times, so use the table under Q3 (`solve_times.csv`), not those columns.

## 4. For the team

1. **Set `eta_ref` per flight from the forecast.** Solve the trip optimum once before the flight (a
   few seconds for most winds) and use its marginal efficiency as `eta_ref`. This is the two-layer
   idea in `model_and_mpc.md`, with one number passed down. Not implemented: the matched values in
   this note were typed in from the optimum (`MATCHED_ETA`). It needs the team's agreement because it
   changes what the energy MPC is given.
2. **Report rising-air results in joules**, not percent, and keep the trip optimum in the plots. It
   shows how much there is to gain: 12% over WO in rising air, 2% in sinking air.
3. **State the misplaced-column result as a limit.** The drifting errors scale or offset the
   forecast; they never move it. For a localized wind, position error is the one that hurts.
4. **Not fixed or not tested:** how long λ lags behind a change in the wind (only its path was
   plotted), the slow-down near the goal, λ sitting on its floor in rising air, why longer
   horizons are worse here, and the trip optimum for rising air with the goal 50 m lower (the solver
   stopped at its time limit).

## 5. Files and how to reproduce

- `experiments/bump_study.py`: the flights, the trip optimum and the metrics table.
- `analysis/bump_figures.py`: the figures, `summary.csv` and `solve_times.csv` in
  `reports/rising_sinking_air/`.
- `tests/test_bump_study.py`: checks of the study.

```
python -m experiments.bump_study     # 565 flights, about 30 minutes on 10 workers; cached in results/bump
python -m experiments.bump_study --timing    # solve time by horizon, one flight at a time, about 5 minutes
python -m analysis.bump_figures      # figures and summary.csv
python -m experiments.bump_study --groups headline matched    # one part only
```
