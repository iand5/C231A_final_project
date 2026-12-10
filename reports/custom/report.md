# Custom wind: what the energy MPC does when the wind changes along the route, and why

Dillon Alcouffe. ME C231A / EE C220B final project: energy-aware MPC for a small fixed-wing plane in wind. 6 December 2026. Code: branch `dillon/custom` (built on `main`, f84e7e6), pull request 5.

## In short

- **What η<sub>ref</sub> does.** The energy MPC plans only 10 s ahead. η<sub>ref</sub> is the exchange rate it uses to value the height and speed the plane has left at the end of each plan, in battery joules.
- **One value per flight is right, even when the wind changes.** The best possible trip keeps the same value from start to finish, through a headwind turning into a tailwind and through rising air. Theory agrees: on an optimal trip a joule of stored energy is worth the same everywhere, unless a limit such as zero throttle is reached.
- **Changing it with the local wind is worse.** Re-setting η<sub>ref</sub> at every re-plan from the wind where the plane is loses to one value per flight in 4 of 5 winds.
- **The right value depends on the route.** It ranges from 0.451 to 0.493 over the five winds. The current fixed 0.45 is right for the plain front and costs up to 5.9% with rising air.
- **How to set it.** With a forecast, compute it once per flight from the whole route. Without one, use 0.47: it is never more than 1.7 points behind the best fixed value in any of the five winds (0.45: up to 10.3), though it was tuned on these same winds.
- **Two risks to fix or report.** With forecast errors, the energy MPC drops below V<sub>min</sub> in 33–37 of 50 flights; a speed margin of 0.8 m/s instead of 0.3 cuts that to 14, for about 1–2% of energy. And rising and sinking air forecast 150 m off costs every forecast user 4–30%.

## Summary

- **Question.** The still-air, uniform-wind and rising/sinking-air studies all found that the energy MPC wins only when its exchange rate η<sub>ref</sub> (how many joules of stored height and speed one battery joule buys) is matched to the wind. In those cases the wind is one kind everywhere, so one matched value exists. This study flies five winds that *change along the route* (a headwind that turns into a tailwind, the same with rising air early or late, alternating rising and sinking air, and a lee wave), where no single local value fits the whole trip. Is there still one right η<sub>ref</sub>, and how should the controller set it?
- **There is still one right value per trip.** The trip optimum (the least battery energy any controller could use) holds one marginal efficiency for the whole trip, through a 5 m/s headwind turning into a 6 m/s tailwind and through 2 m/s of rising air: interquartile range 0.450–0.451, 0.482–0.484 and 0.464 in the three front winds. In an energy-state view this is expected: 1/η<sub>ref</sub> is the price of stored energy, a costate, and it stays constant along an optimal trip unless a limit is active.
- **Matching η<sub>ref</sub> to the local wind at every re-plan is therefore the wrong rule.** It beats the current 0.45 in the early-lift, late-lift and wave winds, but loses to a single per-flight value in 4 of 5 winds: it buys height in rising air, where height is cheap, and sells it at a loss a window later.
- **One value per flight works.** With the trip optimum's value (an oracle, since it needs the true wind) the energy MPC beats the measured-wind baseline in all five winds, by 1.5 to 4.4% of fair energy. The route average of the locally matched value, which needs only the forecast, gets +0.6 to +4.5%. The current 0.45 loses 5.9% (front with early lift) and 2.9% (lee wave).
- **The forecast-wind baseline is the hardest opponent in up-and-down air**: +3.8% (street) and +4.5% (wave) against the measured-wind baseline, ahead of every energy MPC except the oracle in the street.
- **With forecast errors the energy MPCs break the speed limit, not the energy budget.** They fly long stretches at the planning limit, 0.3 m/s above V<sub>min</sub>, and dip below V<sub>min</sub> for more than 0.5 s in 33 to 37 of 50 flights. A 0.8 m/s margin cuts this to 14 of 50, the same as the measured-wind baseline, for about 1–2% of energy.
- **Without a forecast of the route's wind, use 0.47, not 0.45.** Fixed at 0.47, the energy MPC is never more than 1.7 points behind the best fixed value for any of the five winds (0.45: up to 10.3) and averages +2.4% against the measured-wind baseline, as much as the per-flight route average. The value was picked on these same five winds.
- **A wind feature forecast in the wrong place is the main risk.** A front 150 m off costs nothing; a lift/sink street 150 m off costs every controller that uses the forecast 4 to 30% against the measured-wind baseline.

## 1 Setup

**Route.** As in every case: start in trim at 100 m and 12.35 m/s, goal 1500 m ahead at 100 m, the run ends 20 m from the goal. N = 20, Δt = 0.5 s, actuator lag on.

**The five winds** (`experiments/custom/fields.py`), built from the shared wind pieces so the same formula runs in the simulator and the controllers:

| Wind | Definition | Locally matched η<sub>ref</sub> along the route |
|---|---|---|
| front | 5 m/s headwind, smooth switch (80 m wide) to a 6 m/s tailwind at 800 m | 0.467, then 0.437 |
| front + early lift | front, plus a 2 m/s rising column (σ = 80 m) at 500 m, in the headwind | 0.467, 0.60 in the column, 0.437 |
| front + late lift | front, plus the same column at 1100 m, in the tailwind | 0.467, 0.437, 0.60 in the column |
| lift/sink street | columns of +2, −2, +2, −2 m/s at 300, 600, 900, 1200 m | 0.60 to 0.436 and back, twice |
| lee wave | 3 m/s headwind and vertical wind 1.5 sin(2πx / 500 m) · exp(−(z − 100 m) / 150 m), a `Custom` piece | 0.446 to 0.60, three times |

**Controllers.** The three from `main`, unchanged, and four versions of the energy MPC:

| Short | Controller |
|---|---|
| ZW | still-air best speed, follows the straight line from start to goal (`Baseline_zero_wind_optimized`) |
| WO | best speed for the wind measured over the last 5 s, holds altitude (`Baseline_wind_optimized`); the main opponent |
| FO | best speed for the *forecast* wind along the plan, holds altitude (`Baseline_forecast_wind_optimized`) |
| E<sub>0.45</sub> | energy MPC as on `main`, η<sub>ref</sub> = 0.45 |
| E<sub>flight</sub> | energy MPC, one η<sub>ref</sub> per flight: the locally matched value averaged along the forecast route at 100 m |
| E<sub>replan</sub> | energy MPC, η<sub>ref</sub> recomputed before every solve: the locally matched value averaged over the points of the last plan (the window about to be flown) |
| E<sub>replan,m</sub> | E<sub>replan</sub> with a larger speed margin (m): planning with V ≥ V<sub>min</sub> + 0.8 m/s instead of + 0.3 |
| E<sub>oracle</sub> | energy MPC with η<sub>ref</sub> = the trip optimum's median marginal efficiency (needs the true wind in advance: an upper bound, perfect forecast only) |
| optimum | Landon's trip optimum, adapted to any wind field: one open-loop problem over the whole trip, wind known, no lag, ending level at cruise speed 20 m before the goal |

E stands for energy MPC. In the code and in `summary.csv` the same controllers are written E045, Eflight, Ereplan, Ereplan_m and Eoracle.

The variable-η<sub>ref</sub> controllers are `ScheduledEnergyMPC` (`experiments/custom/eta.py`): `EnergyMPC` with η<sub>ref</sub> turned from a constant into a solver parameter. With a fixed value it returns the same input as `EnergyMPC` (tested). The margin variant changes the planning margin only while its controller is built (tested). Nothing in `flightlab/` is edited.

**Locally matched η<sub>ref</sub>** (Eric's rule): for a wind (w<sub>x</sub>, w<sub>z</sub>), take the speed to fly V\* from the baselines' table, the throttle δ<sub>t</sub>\* that holds altitude there (clipped at 0 in strong lift: motor off), and the marginal efficiency η\* = ∂(T V)/∂P<sub>b</sub> at (V\*, δ<sub>t</sub>\*). It is tabulated once on the speed-to-fly grid and kept in 0.35–0.65. It reproduces Eric's values: 0.471 (headwind 6 m/s), 0.433 (tailwind 8), 0.495 (rising 0.5), 0.440 (sinking 0.5).

**Flights.** 445 closed-loop flights and 5 trip optima:

| Group | What | Flights |
|---|---|---|
| perfect | 5 winds × 8 controllers, perfect forecast | 40 |
| errors | 5 winds × 7 controllers (not the oracle) × 2 error sizes (1×, 2×) × 5 seeds; drifting scale and added errors ("both"), τ = 30 s | 350 |
| shift | front, front + early lift, street; forecast features 150 m early or late; the 5 controllers that use the forecast | 30 |
| sweep | 5 winds × energy MPC with η<sub>ref</sub> fixed at 0.46, 0.47, 0.48, 0.49, 0.50, perfect forecast | 25 |

**Scoring.** Fair energy, priced at 0.45 for every flight (battery energy minus stored energy gained / 0.45). A flight *fails* if it misses the goal or breaks a limit for more than 0.5 s (the rule of the other studies; the goal cone counts beyond 1 m). All 445 flights reach the goal.

## 2 Perfect forecast

| Wind | Optimum [J] | ZW | WO [J] | FO | E<sub>0.45</sub> | E<sub>flight</sub> | E<sub>replan</sub> | E<sub>replan,m</sub> | E<sub>oracle</sub> |
|---|---|---|---|---|---|---|---|---|---|
| front | 9643 | −2.6% | 9837 | +0.2% | +1.5% | +1.5% | +1.0% | +0.8% | +1.5% |
| front + early lift | 5335 | −14.8% | 5902 | +0.4% | −5.9% | **+4.5%** | +2.2% | −0.7% | +4.4% |
| front + late lift | 7924 | −5.6% | 8200 | +0.4% | +0.8% | +0.6% | +1.2% | +0.6% | **+2.1%** |
| lift/sink street | 6490 | −18.7% | 7180 | +3.8% | +1.6% | +3.4% | +1.4% | −0.2% | **+4.1%** |
| lee wave | 8094 | −22.5% | 9042 | **+4.5%** | −2.9% | +1.8% | +0.2% | −1.2% | +2.5% |

*Table 1: Fair energy saved against WO (positive: less energy than WO). Every flight is clean.*

![Fair energy above the trip optimum](figures/headline.png)

*Figure 1: Fair energy above the trip optimum, perfect forecast.*

- **The front alone needs nothing.** The headwind half wants 0.467, the tailwind half 0.437; they average to 0.452 and the trip optimum holds 0.451, so the current 0.45 is already right and every energy MPC is 0.8–1.5% ahead of WO and within 1.2% of the optimum.
- **Rising air is where 0.45 fails.** With the column early in the route, E<sub>0.45</sub> climbs to 169 m in it (the optimum tops out at 135 m) and spends the rest of the trip gliding down the goal cone with the motor off, arriving 11.4 m high and fast, the same failure Landon found in his column. Every matched option avoids it.
- **Per-flight versus per-re-plan.** E<sub>flight</sub> beats E<sub>replan</sub> in four winds; the exception is the late column, where the route average (0.481) overshoots the trip value (0.464) and E<sub>replan</sub>'s lower value in the long tailwind happens to be closer (Figure 3).
- **The oracle bounds what a better per-flight rule could give**: it is the best energy MPC, or within 0.1 point of it, in all five winds, and gains most where the route average is furthest off (late lift: +2.1% against +0.6%).
- **Up-and-down air favours the forecast baseline.** In the street and the wave, FO holds altitude and slows over lift and speeds through sink; it ends 6.5% (street) and 6.7% (wave) above the optimum, against 6.1% and 8.9% for the oracle energy MPC, so in the wave it is the best controller flown.

![Front plus early lift](figures/profile_front_lift.png)

*Figure 2: Front + early lift, perfect forecast. E<sub>0.45</sub> (yellow) climbs to 169 m in the column and glides down for the rest of the trip; E<sub>flight</sub> (pink) holds η<sub>ref</sub> = 0.475 for the whole flight; it climbs to 144 m (the optimum: 135 m) and arrives 10.6 m high but at cruise speed, not 18.7 m/s. Both per-re-plan versions follow the optimum's shape (dashed) more closely but stay above it after the column.*

The same profiles for the other four winds are in Appendix A (Figures A1–A4).

## 3 Why one value per trip, not per window

The energy MPC's cost is

J<sub>E</sub> = E<sub>used</sub> − (E<sub>N</sub> − E<sub>0</sub>) / η<sub>ref</sub> + λ d<sub>N</sub>,

so 1/η<sub>ref</sub> is the battery price it puts on one joule of stored energy E = mgz + ½mV² at the end of the window: a terminal cost that stands in for the value of stored energy to the rest of the trip. In the planned flight, the controller keeps the throttle where one more battery joule buys η<sub>ref</sub> joules of thrust power, so η<sub>ref</sub> sets where it climbs, holds or descends.

For the whole trip the right price is a costate. In an energy-state approximation (stored energy as one state, with drag and wind not depending on how it is split between height and speed), stored energy does not appear in the Hamiltonian, so its costate is constant along any part of the optimal trip where no limit is active. The optimal throttle then keeps ∂(T V)/∂P<sub>b</sub> at the same value everywhere: one exchange rate for the whole trip, whatever the local wind. The price is set by the trip as a whole (how much free energy the route offers and where), not by the wind at any one point.

Figure 3 shows that the trip optimum behaves this way. In the three front winds its marginal efficiency is flat to within 0.002 while the locally matched value moves between 0.437 and 0.60. In the street it stays within about 0.455–0.49; in the wave it varies (about 0.42–0.58) and the motor is off for 12% of the trip, so a limit (zero throttle) is active and the costate is free to change.

![eta_ref along the trip](figures/eta_along_trip.png)

*Figure 3: The locally matched η<sub>ref</sub> (gray), the trip optimum's marginal efficiency where the motor is on (black), and the values the controllers used.*

| Wind | Trip optimum: median (IQR) | E<sub>flight</sub>: route average | E<sub>oracle</sub> saving vs WO | E<sub>flight</sub> saving vs WO |
|---|---|---|---|---|
| front | 0.451 (0.450–0.451) | 0.452 | +1.5% | +1.5% |
| front + early lift | 0.482 (0.482–0.484) | 0.474 | +4.4% | +4.5% |
| front + late lift | 0.464 (0.464–0.464) | 0.481 | +2.1% | +0.6% |
| lift/sink street | 0.473 (0.463–0.480) | 0.491 | +4.1% | +3.4% |
| lee wave | 0.493 (0.451–0.527) | 0.504 | +2.5% | +1.8% |

*Table 2: The trip value and the route average. Where they are close, E<sub>flight</sub> matches the oracle; where the average is 0.017–0.018 too high (late lift, street), it gives up 0.7–1.5 points.*

The per-re-plan rule does the opposite of the optimum. Entering a column its value rises to 0.60, so height becomes cheap and it climbs; a window after the column its value is back to 0.44–0.47, height is now worth less, and it sells the height at the lower price. Buying high and selling low costs energy, and it also ends the flight 7–9 m off the goal altitude in four winds. The rule only looks one window (10 s, about 125 m) ahead, while the price of stored energy depends on the whole route.

## 4 Forecast errors

Each controller meets the same drifting errors (seeds 1–5): the forecast wind scaled by 1 + ε (σ<sub>ε</sub> = 0.2) plus wind the forecast missed (σ = 0.5 m/s horizontal, 0.3 m/s vertical), τ = 30 s, at 1× and 2× these sizes.

| Controller | Fail (> 0.5 s) | Fail (> 1 s) | Fail (> 2 s) | Lowest airspeed [m/s] | Median time within 0.5 m/s of V<sub>min</sub> [s] |
|---|---|---|---|---|---|
| ZW | 2 / 50 | 1 | 1 | 10.89 | 0 |
| WO | 14 / 50 | 11 | 8 | 9.77 | 11 |
| FO | 19 / 50 | 17 | 9 | 9.74 | 13 |
| E<sub>0.45</sub> | 36 / 50 | 25 | 18 | 9.57 | 23 |
| E<sub>flight</sub> | 37 / 50 | 27 | 19 | 9.56 | 30 |
| E<sub>replan</sub> | 33 / 50 | 24 | 19 | 9.54 | 24 |
| **E<sub>replan,m</sub>** | **14 / 50** | **7** | **7** | **10.03** | **1** |

*Table 3: Failed forecast-error flights (all winds, 1× and 2×) by how long a limit is broken. V<sub>min</sub> = 10.6 m/s.*

149 of the 155 failed flights spend more than 0.5 s below V<sub>min</sub>; the other 6 break the goal cone or the flight-path-angle limit. The cause is where the energy MPCs fly: wherever the air rises or the wind is behind, their best speed is at or below the planning limit V<sub>min</sub> + 0.3 = 10.9 m/s, and they stay there for 13–72 s per flight even with a perfect forecast. A drifting error of a few tenths of a m/s then carries the real plane under V<sub>min</sub>. This is the tailwind result of the uniform-wind study, now in every wind with lift. With a 0.8 m/s margin the energy MPC fails no more often than WO and never goes below 10.03 m/s.

![Savings under forecast error](figures/forecast_errors.png)

*Figure 4: Fair energy saved against WO at 1× the default error size, over clean pairs (dots: seeds; bars: mean). No bar: no clean pair. E<sub>flight</sub> has clean pairs in only 11 of 25 (none in the two lift winds); where it has them it saves the most of the four (+5.8% front, +3.9% street, +4.3% wave).*

At 1× error, with the 0.8 m/s margin all 25 flights are clean, and the energy MPC is ahead of WO in the three front winds (+3.3%, +4.3%, +2.5%) and level in the street and the wave (−1.5%, −0.1%). Against FO it is level or behind (+0.3 to −7.6%). Without the margin there are too few clean flights in the lift winds to compare (0 of 5 for every energy MPC with early lift). At 2× most controllers fail most flights in the front winds and the wave, WO included (front: WO 3/5, FO 4/5), and there are too few clean pairs to compare energy.

## 5 Features forecast in the wrong place

The controller is given the same wind with the front, the columns or the wave shifted 150 m along the route; the plane flies the true wind. WO uses no forecast, so its perfect-forecast flight is the reference.

| Wind | Shift | FO | E<sub>0.45</sub> | E<sub>flight</sub> | E<sub>replan</sub> | E<sub>replan,m</sub> |
|---|---|---|---|---|---|---|
| front | −150 m | +0.5% | +1.1% | +1.1% | +0.6% | +0.7% |
| front | +150 m | −0.9% | +0.7% | +0.7% | +0.3% | +0.2% |
| front + early lift | −150 m | −6.2% | −0.4% | +7.1% | +2.9% | +0.7% |
| front + early lift | +150 m | −6.7% | −20.0% | −12.0% | −13.9% | −13.9% |
| lift/sink street | −150 m | −19.6% | −4.5% | −5.5% | −8.0% | −9.5% |
| lift/sink street | +150 m | −23.0% | −25.9% | −28.2% | −30.2% | −27.6% |

*Table 4: Fair energy saved against WO with misplaced features. All 30 flights reach the goal.*

A misplaced front is harmless: the speed change comes 150 m early or late and the trip is long. A column forecast *later* than it is costs 12–20%: the plane meets the real lift without preparing, then slows and climbs for lift that is not there. Forecast 150 m early, the column costs little, and the per-flight version even gains (+7.1%); one flight each, so this is not a trend. The street is the worst case: shifted 150 m it is close to half a wavelength out of phase, lift forecast over sink, and every controller that trusts the forecast loses 4–30% against one that ignores it. Landon found the same weakness for a single column (13% for 200 m in sinking air).

## 6 When the route's wind is not known: one fixed value for every wind

Sections 2–3 set η<sub>ref</sub> per flight from a forecast of the whole route. Without one, the controller needs a single value for any wind. To see what that costs, each wind was flown with η<sub>ref</sub> fixed at 0.46, 0.47, 0.48, 0.49 and 0.50, perfect forecast otherwise (25 more flights, all clean); 0.45 is E<sub>0.45</sub> from Section 2.

| Wind | Trip value | 0.45 | 0.46 | 0.47 | 0.48 | 0.49 | 0.50 | E<sub>oracle</sub> |
|---|---|---|---|---|---|---|---|---|
| front | 0.451 | **+1.5%** | +1.2% | −0.2% | −1.6% | −2.9% | −4.3% | +1.5% |
| front + early lift | 0.482 | −5.9% | +0.9% | +4.1% | **+4.4%** | +3.8% | +2.7% | +4.4% |
| front + late lift | 0.464 | +0.8% | **+2.1%** | +1.9% | +0.8% | −0.9% | −2.5% | +2.1% |
| lift/sink street | 0.473 | +1.6% | +3.3% | **+4.1%** | **+4.1%** | +3.5% | +2.8% | +4.1% |
| lee wave | 0.493 | −2.9% | +0.9% | +2.3% | **+2.8%** | +2.6% | +2.1% | +2.5% |
| Worst, points behind the best value for that wind | | 10.3 | 3.5 | **1.7** | 3.1 | 4.5 | 5.8 | |

*Table 5: Fair energy saved against WO with η<sub>ref</sub> fixed for every wind (bold: best fixed value in that wind).*

- **0.47 is the best single value.** It is never more than 1.7 points behind the best fixed value for the wind, against 10.3 for the current 0.45, and averages +2.4% against WO across the five winds (0.45: −1.0%). Its worst wind is the plain front (−0.2%), where 0.45 is right.
- **The trip value predicts the best fixed value** in four winds (0.451 → 0.45, 0.482 → 0.48, 0.464 → 0.46, 0.473 → 0.47–0.48). The exception is the wave (trip value 0.493, best 0.48), where the motor is off for part of the optimum and one value is not exact (Section 3).
- **η<sub>ref</sub> also sets where the plane arrives in the goal cone.** Below the trip value it keeps too much height and arrives near the top edge (up to +11.6 m); above it, near the bottom edge (down to −11.2 m). The switch from high to low comes close to the trip value in every wind.
- **On these five winds a well-chosen constant is as good on average as the per-flight route average** (E<sub>flight</sub> averages +2.4% too), because the route average overshoots in the late lift and the street. But 0.47 was picked on the same five winds it is scored on, so it is a tuned value, not a tested rule.

## 7 The open questions, for winds that change along the route

| Question | Answer here |
|---|---|
| Does the λ update work? | Not tested separately (same update as `main`); mean λ 5.0–6.9 J/m across the winds. |
| How sensitive is it to η<sub>ref</sub>? | Very: in the front, about 1.4 points per 0.01 above 0.46 (Table 5). One value per trip is right; 0.45 costs up to 10 points with lift; a value updated from the local wind loses to one value per flight in 4 of 5 winds. |
| Is a 10 s window long enough? | Not tested here (Landon: N = 20 is best for a column). The per-re-plan rule fails because it sees only the window. |
| Does it reach the goal reliably? | Yes, 445 of 445. E<sub>0.45</sub> arrives at the cone edge (+11 m) in the lift winds; the oracle within 4.3 m. |
| Does the cost match the metric? | Only when η<sub>ref</sub> is near the trip value; the metric prices stored energy at 0.45. |
| How much forecast error can it handle? | In energy, at 1×: ahead of or level with WO, with the 0.8 m/s margin. In limits: not without the margin. In feature position: a lift/sink street 150 m off is worse than no forecast. |
| Does it stay stable? | No oscillations seen. Worst solve 0.9–1.3 s against the 0.5 s step, near the goal (as in the still-air study); 3 solver failures in 50 E<sub>flight</sub> error flights. |

## 8 Suggestions for the team

1. **Set η<sub>ref</sub> once per flight from the forecast**, not per re-plan. The route average is a simple first rule. A better one is the marginal efficiency of a quick trip optimum on the forecast before take-off (the oracle's rule applied to the forecast); this is not implemented. **Without a forecast, use 0.47 instead of 0.45** (Section 6).
2. **Raise the energy MPC's speed margin** from 0.3 to about 0.8 m/s, or score the dips with the 2 s tolerance the uniform-wind study used. With 0.3 m/s the energy MPC is the controller most likely to break V<sub>min</sub> in every wind with lift.
3. **Say in the report that the forecast baseline is strong in up-and-down air** and that a misplaced feature can make a forecast worse than none. Both are fair-comparison results the GSI asked for.

## 9 Limitations

- Fair energy is priced at 0.45 for every flight, whatever η<sub>ref</sub> the controller used, as in the other studies.
- The costate argument is an energy-state approximation; it explains the flat optimum in Figure 3 but is not a proof.
- Five seeds per error setting; horizon, λ and the terminal options of the still-air study are not tested on these winds.
- The trip optimum has no actuator lag or forecast error and ends at cruise speed, so it is a lower bound, not a reachable target.
- The fixed-value sweep is perfect forecast only, and 0.47 is chosen and scored on the same five winds; other winds (a uniform tailwind, sinking air) may want a lower value.

## 10 Files and how to reproduce

- `docs/custom_wind.md`: the short findings note. `reports/custom/tables.md`: every table. `reports/custom/summary.csv`: every metric of every flight.
- `experiments/custom/`: `fields.py` (winds), `eta.py` (matched η<sub>ref</sub>, `ScheduledEnergyMPC`), `optimum.py` (trip optimum), `study.py` (flights), `figures.py` (figures and tables). `tests/test_custom.py`: 14 checks.

```
pip install -e .
python -m pytest tests/test_custom.py
python -m experiments.custom.study --workers 16     # about 10 minutes; cached in results/custom/runs
python -m experiments.custom.figures
pip install markdown && python reports/custom/build_pdf.py
```


## Appendix A: Flight profiles for the other four winds

Each figure has the same layout as Figure 2. From top to bottom: the wind at 100 m, altitude, airspeed, throttle and the η<sub>ref</sub> each controller used. The colours are also the same: measured-wind baseline (orange), E<sub>0.45</sub> (yellow), E<sub>flight</sub> (pink), E<sub>replan</sub> (green), E<sub>replan,m</sub> (purple) and the trip optimum (dashed). All flights have a perfect forecast. E<sub>flight</sub>'s η<sub>ref</sub> is a flat line: one value, the forecast route average, for the whole flight.

![Front](figures/profile_front.png)

*Figure A1: Front. E<sub>0.45</sub> and the trip optimum both climb to about 119 m in the headwind and give the height back in the tailwind. E<sub>flight</sub> (0.452) does the same, to 115 m, and arrives at the goal altitude. The per-re-plan versions stay near 100 m and fly about 10 m low after the switch. Every energy MPC is within 1.2% of the optimum here.*

![Front plus late lift](figures/profile_front_late.png)

*Figure A2: Front + late lift. E<sub>0.45</sub> climbs to 118 m in the headwind and again to 128 m in the column at 1100 m (the optimum tops out at 105 m). It then glides down to the goal with the motor off and arrives at 15 m/s. E<sub>flight</sub>'s route average (0.481) is above the trip value (0.464): it dives to 67 m after the front (the optimum: 88 m) and arrives 10.5 m low.*

![Lift/sink street](figures/profile_street.png)

*Figure A3: Lift/sink street. Every controller slows in the rising air and speeds up through the sinking air, as the optimum does. E<sub>0.45</sub> builds up height over the trip (154 m against the optimum's 126 m), turns the motor off after about 1330 m and arrives at 15 m/s. E<sub>flight</sub> (0.492, above the trip value 0.473) follows the optimum's shape but lower, down to 86 m, and arrives 9.9 m low.*

![Lee wave](figures/profile_wave.png)

*Figure A4: Lee wave. The trip optimum dives to 69 m in the sinking air. E<sub>flight</sub> (0.504) is the only controller that also gives up height there, down to 75 m; the others stay above about 97 m. E<sub>0.45</sub> climbs to 146 m. The η<sub>ref</sub> matched to the local wind swings between 0.45 and 0.60 three times.*
