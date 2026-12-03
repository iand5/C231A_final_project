# Open questions in uniform horizontal wind: findings

Eric Lee, 12/3. Branch `eric/uniform-wind-tests`. Design: `docs/superpowers/specs/2026-12-02-open-questions-uniform-wind-design.md`.

`docs/model_and_mpc.md` ("Open questions to test", under "Energy-aware MPC") lists seven things that
could go wrong with the energy MPC. This note answers each of them in uniform horizontal wind, which
is my part of the project, with still air as the reference.

## What was run

Three cases, all flying 1.5 km to a goal at 100 m (unless Q4 moves the goal):

- **still air** (case 1)
- **headwind**, 6 m/s (case 2)
- **tailwind**, 8 m/s (case 3)

Actuator lag is on unless stated. "Forecast error" means the default `ErrorModel` (scale error
σ_ε = 0.2, added error σ_e = 0.5 m/s horizontal and 0.3 m/s vertical, correlation time τ = 30 s),
seeds 1-5. "Scale" errors multiply the forecast wind, so in still air they do nothing; still air is
therefore never flown with scale-only errors. Note that the added error has a vertical part, so even
"uniform horizontal wind" flights with added error meet some rising and sinking air.

Three terms used throughout:

- **λ (lambda)**: the energy MPC's estimate of battery energy per meter for the rest of the trip
  (J/m). It prices the distance left at the end of the 10 s window. After each solve it is reset to
  what the plan just achieved: (planned battery energy − credit for stored energy) / planned gain.
  For uniform wind the best possible value is known from `speed_to_fly.py`: 9.2 J/m (6 m/s headwind),
  5.1 J/m (still air), 3.0 J/m (8 m/s tailwind). I call these the *table values*.
- **η_ref (eta_ref)**: the exchange rate between battery energy and stored energy (height and speed),
  default 0.45. Gaining 1 J of stored energy is credited as 1/0.45 J of battery.
- **Fair energy**: battery energy used minus (stored energy gained) / η_ref. This is the score. A plane
  that ends lower than it started pays for the height it used.

A flight **fails** if it does not reach the goal or breaks a limit (altitude below 20 m or above
300 m, |γ| > 30°, airspeed below 10.6 m/s) for longer than one control step (0.5 s). **Savings** are
the energy MPC's fair energy saved against the baseline, in %, positive means the energy MPC used less.
They are averaged only over seeds where *both* flights are clean, and the failures of each controller
are always shown next to them. Perfect-forecast and forecast-error flights are never averaged together.

**Scripts** are in `experiments/open_questions/`, one per question (`q1_lambda.py` ... `q7_stability.py`,
shared code in `common.py`). Each one flies its runs in parallel, caches them under
`results/open_questions/runs/`, and writes `results/open_questions/qN/table.csv` (one row per flight),
`savings.csv` and figures. `results/` is not in git, so the figures named below have to be regenerated
with the script for that question. To rerun one question from the repo root:

    python -m experiments.open_questions.q1_lambda --workers 12        # add --fresh to ignore the cache

Use `--fresh` after any change under `energy_mpc/`: the cache key covers the flight settings, not the
code, so without it the old logs are reused. Q5 flies nothing; it reads the Q1, Q2 and Q6 tables and
logs, so run those first. The full set ran on 12/3 with 0 errors (`results/open_questions/full_run.log`):
the scripts requested 458 runs (52 + 10 + 12 + 18 + 48 + 12 + 306), and fewer were actually flown
because runs shared between scripts are read from the cache (`runs/` holds 423 distinct full-length
flights).

**The yardstick.** Steady horizontal wind only changes ground speed, so the best flight is "hold
altitude at the best-range speed for that wind". The baseline already does this for the forecast wind.
So with a perfect forecast the energy MPC can at best tie the baseline; a tie is the correct result.
The design also predicted that forecast error would not help the energy MPC: λ comes from the plan,
the plan is built on the forecast, so λ should settle at the *forecast* wind's table value and the
energy MPC should be as blind to the error as the baseline.

## Summary

| # | Question | Answer in uniform wind | vs prediction |
|---|---|---|---|
| 1 | Does the λ update work? | Yes, it reaches its plateau within 1 s. But the plateau depends only on the forecast, never on the true wind. | Confirmed |
| 2 | Sensitivity to η_ref | Strong. 0.35 climbs over 100 m and breaks the climb-angle limit; 0.6 dives (to 20 m in the headwind). Even 0.45 climbs 41 m in the headwind. | Not confirmed (expected level flight) |
| 3 | Is a 10 s window long enough? | Yes. N = 20 (10 s) and N = 40 tie in still air and the tailwind; in the headwind N = 20 is 1% better. N = 10 is the worst in all three. | Confirmed |
| 4 | Does it reach the goal reliably? | All 48 flights reached the goal. 5 energy and 2 baseline flights broke a limit on the way. | Confirmed for reaching; limits are a problem |
| 5 | Does the cost match the metric? | The pricing matches, but battery and fair energy differ by up to 16% on average for the energy MPC because it trades height. It ends at the edge of the goal cone and often flies near V_min. | Partly (expected battery ≈ fair) |
| 6 | How much forecast error can it handle? | No saving at any error size. In the headwind a small, consistent loss (1.1-2.4% in 9 of the 11 headwind error rows; the other two are size-2 rows with few clean pairs) that does not grow with error size, the same as with a perfect forecast (−1.40%). The energy MPC fails more often: 39 of 153 flights against 22 for the baseline with the 0.5 s breach tolerance (19 vs 9 at 1 s, 3 vs 0 at 2 s; most failures are V_min dips of 0.5-2 s). | Confirmed, plus more failures |
| 7 | Does it stay stable? | No oscillation in either controller, with or without lag. | Confirmed |

---

## Q1. Does the λ update work?

**Question.** λ is meant to estimate the energy cost of the rest of the trip. Does it settle at a
sensible value, how fast, how often is the minimum-progress constraint active, and does updating it
beat holding it fixed?

**What was run** (`experiments/open_questions/q1_lambda.py`). The energy MPC in four versions:
λ updating (as built); λ fixed at 5.11 (still-air value); λ fixed at the forecast wind's table value;
and an "oracle" with λ fixed at the table value for the wind the flight actually met (mean of the
true wind over the baseline flight with the same seed). Perfect forecast in all three cases, plus
scale-only errors (seeds 1-5) in the headwind and tailwind. The oracle is only flown with errors,
since with a perfect forecast it equals "fixed forecast".

**Figure.** `results/open_questions/q1/lambda.png`: λ against time, one panel per case.

**Where λ settles.** The plateau is the median of λ over 20 s ≤ t ≤ 0.6 × flight time, from the
logged `lambda` in each run (snippet A in the appendix). The last column is the table value for the
mean true wind each energy-MPC flight met; the oracle's fixed λ uses the baseline flight's mean true
wind instead, which gives 8.744 to 9.685 in the headwind and the same 2.926 to 3.155 in the tailwind.

| Case | Table value, forecast wind | λ plateau, perfect forecast | λ plateau, 5 scale-error seeds | Table value for the true wind of those seeds |
|---|---|---|---|---|
| still air | 5.107 | 4.961 | (not flown) | |
| headwind | 9.162 | 8.851 | 8.851 to 8.854 | 8.760 to 9.699 |
| tailwind | 3.039 | 2.960 | 2.957 to 2.967 | 2.926 to 3.155 |

- λ starts at 5.11 and stays within 2% of its plateau from t = 1.0 s (the second solve) or earlier in
  every flight except tailwind seed 3 (12.0 s, from small wobbles). So it settles fast.
- The plateau sits about 3% below the table value in all three cases. That is the plan's own energy
  per meter, which is slightly lower than the steady-cruise number.
- **The plateau does not move with the true wind.** In the headwind the five seeds met mean winds
  from 5.58 to 6.48 m/s, whose table values span 8.76 to 9.70 J/m, yet λ settled at 8.851-8.854 in
  every one. The same holds in the tailwind. λ only knows what the forecast says.
- In the headwind λ first goes more than 2% above its plateau at t = 127.5-142.5 s (133.5 s with a
  perfect forecast) and ends at 9.22-9.48 J/m. This is when the
  plane comes down from the height it gained (see Q2): losing height makes the stored-energy credit
  negative, which raises (energy − credit)/gain.
- The minimum-progress constraint was **never active** (`progress active` = 0 in every Q1 flight).

**Energy** (`results/open_questions/q1/savings.csv`; saving vs baseline, %, over clean pairs):

| Case, forecast | updating | fixed 5.11 | fixed forecast | oracle | failures, baseline / updating |
|---|---|---|---|---|---|
| still air, perfect | −0.17 | −0.17 | −0.17 | | 0 / 0 |
| headwind, perfect | −1.40 | −8.86 | −1.48 | | 0 / 0 |
| headwind, scale error (5 pairs) | −1.43 | −13.22 | −1.41 | −1.38 | 0 / 0 |
| tailwind, perfect | +0.34 | −1.46 | +0.35 | | 0 / 0 |
| tailwind, scale error | no clean pair | −0.12 (1 pair) | no clean pair | no clean pair | 4 / 4 |

In the tailwind with scale errors, 4 of 5 baseline flights and 4 of 5 flights of each energy variant
except "fixed 5.11" dipped below V_min for more than 0.5 s, so there is at most one clean pair (more in
Q6). "Fixed 5.11" did not fail there: it flies faster than the best speed and finishes 3.26-4.14 s
sooner than the updating version on every seed (snippet B), which leaves more margin above V_min.

**Answer.** The update does its job in one sense: λ gets from the 5.11 start to the right level
almost at once. Holding the still-air value instead costs 8.9% in the headwind with a perfect forecast
and 13.2% with scale errors, because the plane flies too slowly (236.5 s with a perfect forecast, against 172.3 s for the updating
version and 168.3 s for the baseline). But updating
is no better than simply fixing λ at the forecast value (−1.43% vs −1.41% with errors), and even the
oracle, which knows each flight's real mean wind, only gets −1.38%. All three lose about the same
1.4% in the headwind as the updating version does with a perfect forecast (−1.40%). Knowing the true mean wind is worth
almost nothing here, and the λ update does not find it anyway.

**vs prediction: confirmed.** λ settles near the forecast wind's value (about 3% under it), not the
true wind's.

## Q2. How sensitive is it to η_ref?

**Question.** η_ref sets how much stored height and speed are worth. Too low may make the plane climb
for no reason; too high may make it give up altitude to save battery. The design expected level flight
for all three values.

**What was run** (`experiments/open_questions/q2_eta_ref.py`). η_ref = 0.35, 0.45 (default), 0.6,
perfect forecast, all three cases. Fair energy is scored at 0.45 for every flight; a second column
re-scores each flight at its own η_ref.

**Figure.** `results/open_questions/q2/altitude.png`: altitude against x.

**Result** (`results/open_questions/q2/table.csv`):

| Case | η_ref | max \|z − z_G\| [m] | altitude range [m] | fair energy [J] (at 0.45) | fair energy at own η_ref [J] | within limits |
|---|---|---|---|---|---|---|
| still air | baseline | 0.02 | 100-100 | 7559 | 7559 | yes |
| still air | 0.35 | 120.2 | 100-220 | 10954 | 10567 | **no**, \|γ\| > 30° for 1.8 s |
| still air | 0.45 | 3.6 | 100-104 | 7571 | 7571 | yes |
| still air | 0.6 | 62.4 | 38-100 | 8359 | 8127 | yes |
| headwind | baseline | 0.93 | 100-101 | 13616 | 13616 | yes |
| headwind | 0.35 | 133.0 | 100-233 | 16163 | 15955 | **no**, \|γ\| > 30° for 2.98 s |
| headwind | 0.45 | 41.1 | 98-141 | 13806 | 13806 | yes |
| headwind | 0.6 | 80.0 | 20-100 | 14510 | 14282 | **no**, below 20 m for 5.1 s |
| tailwind | baseline | 0.18 | 100-100 | 4506 | 4506 | yes |
| tailwind | 0.35 | 104.7 | 100-205 | 8688 | 8142 | **no**, \|γ\| > 30° for 1.6 s |
| tailwind | 0.45 | 7.8 | 92-101 | 4491 | 4491 | yes |
| tailwind | 0.6 | 41.9 | 58-100 | 5076 | 4846 | yes |

(Fair energies rounded to the nearest J.) Savings at 0.45 pricing
(`q2/savings.csv`): η_ref = 0.6 loses 10.6% in still air and 12.6% in the tailwind; every η_ref = 0.35
flight and the headwind 0.6 flight fail, so they have no saving.

**Answer.** The energy MPC is very sensitive to η_ref. With 0.35 it climbs steeply in the first
200-400 m (to 205-233 m), breaking the 30° climb-angle limit, then glides down to the goal. With 0.6
it dives at the start and climbs back near the end; in the headwind it bottoms out at the 20 m floor.
Re-scoring at its own η_ref does not rescue either one: every off-default flight still uses more than
the baseline. The default 0.45 is close to level in still air (+4 m) and the tailwind (−8 m) but **not
in the headwind**, where it climbs steadily to 141 m and comes back down over the last 300 m. The
quick runs (0.35 climbing, 0.6 diving) are confirmed by the full runs.

My reading (not tested): when the real cost of turning battery into height is lower than 1/η_ref, the
plan sees climbing as a profit and climbs; when it is higher, it sees descending as a profit. The
"right" η_ref is the plane's actual conversion efficiency, which changes with airspeed, so a single
0.45 tuned near still-air cruise is wrong at the faster headwind speed.

**vs prediction: not confirmed.** The design expected level flight for all three values. The plane
only flies near level at the default, and not even then in the headwind.

## Q3. Is a 10 s window long enough?

**Question.** The plane sees only about 125 m ahead. In uniform wind the wind ahead equals the wind
here, so the window length should hardly matter, and solve time should grow with N.

**What was run** (`experiments/open_questions/q3_window.py`). N = 10, 20 (default), 40 steps of 0.5 s,
perfect forecast, both controllers at the same N.

**Figure.** `results/open_questions/q3/window.png`: fair energy and max solve time against N.

**Result** (`results/open_questions/q3/table.csv`, `savings.csv`):

| Case | N | energy MPC fair [J] | saving vs baseline at same N [%] | energy MPC altitude range [m] | energy MPC solve time mean / max [ms] |
|---|---|---|---|---|---|
| still air | 10 | 7664 | −1.39 | 100-122 | 24.7 / 168 |
| still air | 20 | 7571 | −0.17 | 100-104 | 63.7 / 1214 |
| still air | 40 | 7587 | −0.38 | 100-102 | 146.7 / 1686 |
| headwind | 10 | 14055 | −3.22 | 99-155 | 23.8 / 164 |
| headwind | 20 | 13806 | −1.40 | 98-141 | 46.6 / 219 |
| headwind | 40 | 13943 | −2.40 | 98-138 | 86.0 / 414 |
| tailwind | 10 | 4512 | −0.14 | 100-102 | 36.3 / 259 |
| tailwind | 20 | 4491 | +0.34 | 92-101 | 54.5 / 100 |
| tailwind | 40 | 4493 | +0.29 | 91-101 | 73.6 / 151 |

The baseline's fair energy is the same at every N (7559, 13616, 4506 J). All 18 flights reached the
goal within limits. The energy MPC at N = 40 in still air had one solver failure.

**Answer.** 10 s is long enough. N = 20 and N = 40 tie in still air (7571 vs 7587 J, 0.2%) and the
tailwind (4491 vs 4493 J, 0.04%); in the headwind N = 20 is 1.0% lower (13806 vs 13943 J). N = 10 is
the worst in every case: 1.2% above N = 20 in still air and 1.8% in the headwind (it climbs higher
there), only 0.5% in the tailwind. The energy MPC never beats the baseline by more than 0.34% at any N. Mean solve time for the energy MPC grows with N in every case (1.3-2.6× per
doubling of N). Treat timings as rough: flights ran 12 at a time, and the identical still-air N = 20 energy
flight logged a mean of 40.6 ms in Q1 and 63.7 ms here. The max solve times do not follow a clear
pattern for the same reason.

**vs prediction: confirmed.** Little energy difference, solve time grows with N.

## Q4. Does it reach the goal reliably?

**Question.** The goal enters the energy MPC only through λ·d_N and the progress constraint. Does the
plane still reach it when the goal is 30 m above or below the start?

**What was run** (`experiments/open_questions/q4_goal.py`). Goal at +30 m and −30 m (`goal_dz`), all
three cases, perfect forecast and errors (kind "both", scale 1, seeds 1-3), both controllers: 48 flights.

**Figure.** `results/open_questions/q4/altitude.png`: altitude against x, one panel per case and goal.

**Result** (`results/open_questions/q4/table.csv`, `savings.csv`):

- **All 48 flights reached the goal** (final distance 19.66-20.00 m, the goal radius is 20 m).
- **Limit breaches:** 5 energy flights failed (headwind −30 m seed 1; tailwind +30 m seed 3; tailwind
  −30 m seeds 1, 2, 3) and 2 baseline flights (tailwind ±30 m seed 3). Every one was airspeed below
  V_min for more than 0.5 s.
- **Arrival altitude:** the baseline arrives close to the goal altitude (mean |error| 1.65 m, max
  6.56 m). The energy MPC arrives 9-12 m off (mean 10.36 m, max 12.07 m), on the side nearer the
  start: below a raised goal, above a lowered one. The goal cone allows ±10 m at the goal plus
  0.1 m per meter still to go, so it is riding the edge of the cone.

Savings (%, clean pairs; failures baseline / energy):

| Case | goal | perfect | errors, seeds 1-3 |
|---|---|---|---|
| still air | +30 m | +2.58 | +1.65 (3 pairs; 0 / 0) |
| still air | −30 m | +0.97 | +0.80 (3 pairs; 0 / 0) |
| headwind | +30 m | +1.15 | +1.27 (3 pairs; 0 / 0) |
| headwind | −30 m | −1.08 | −0.15 (2 pairs; 0 / 1) |
| tailwind | +30 m | +2.96 | +1.09 (2 pairs; 1 / 1) |
| tailwind | −30 m | +3.08 | no clean pair (1 / 3) |

**Answer.** Reaching the goal is reliable. Staying within limits on the way is not, mostly in the
tailwind (see Q6). The energy MPC's small savings here (about 1-3%) come with arriving about 11 m
short of the goal altitude change, and with paths very different from the baseline's (in the figure
the baseline changes altitude early and holds it; the energy MPC mostly changes it late, and one
still-air error flight dove to 55 m on the way to a +30 m goal). Whether that counts as a fair win
depends on whether the team accepts arriving at the edge of the goal cone; the fair-energy metric already charges it for the height not gained, at η_ref.

**vs prediction: confirmed** for reaching the goal; the limit breaches and the 11 m altitude offset
were not predicted.

## Q5. Does the cost match the metric?

**Question.** The cost and the fair energy metric both price stored energy at η_ref, so they should
agree. Two known gaps: energy the plan spends after passing the goal is counted, and near the goal the
plane slows toward V_min and arrives at the edge of the goal region.

**What was run** (`experiments/open_questions/q5_cost_metric.py`). No new flights; it reads every flight
from Q1, Q2 and Q6 (380 rows). Some flights appear in two source tables; de-duplicating on the pair
(`case`, `label`) leaves 351 distinct flights (snippet G in the appendix). The still-air "added" and
"both" flights have different labels, so they count separately even though they are identical. Per
flight: battery and fair energy, final altitude error, time within 0.5 m/s of V_min, and battery energy
used after the first plan whose end point passes the goal.

**Figure.** `results/open_questions/q5/battery_vs_fair.png`: fair against battery energy, one dot per
flight, with the line battery = fair.

**Result** (`results/open_questions/q5/table.csv`, distinct flights, default controllers only:
energy MPC flights with extra settings such as fixed λ or other η_ref, whose labels contain `_k-`, are
left out). The flight counts below add up to 306; the other 45 of the 351 are those left-out energy
variants. "Error" here is every Q6 error setting (all kinds, sizes and τ), seeds 1-5. Every cell is printed by snippet G:

| Controller | case | forecast | flights | mean \|battery − fair\| / fair | mean time near V_min [s] | mean energy after plan passes goal [J] |
|---|---|---|---|---|---|---|
| baseline | still air | perfect | 1 | 0.1% | 0.0 | 524 |
| baseline | headwind | perfect | 1 | 1.8% | 0.0 | 590 |
| baseline | tailwind | perfect | 1 | 2.2% | 0.0 | 498 |
| energy | still air | perfect | 1 | 0.7% | 6.1 | 314 |
| energy | headwind | perfect | 1 | 6.1% | 0.0 | 0 |
| energy | tailwind | perfect | 1 | 15.6% | 65.3 | 491 |
| baseline | still air | error | 40 | 2.1% | 0.0 | 489 |
| baseline | headwind | error | 55 | 1.5% | 0.0 | 700 |
| baseline | tailwind | error | 55 | 3.1% | 19.5 | 627 |
| energy | still air | error | 40 | 8.6% | 4.9 | 563 |
| energy | headwind | error | 55 | 5.2% | 2.1 | 184 |
| energy | tailwind | error | 55 | 13.0% | 30.1 | 978 |

**Answer.**

- *Battery vs fair.* For the baseline they are within about 3% on average (single flights reach 11.1%
  in still air with errors and 8.0% in the tailwind; snippet G). For the energy MPC they differ by
  0.7-16% on average depending on the case (the 16% upper end is the tailwind perfect-forecast row;
  up to 49% for one tailwind error flight), because it uses height as a store (Q2). The tailwind
  perfect flight is the clearest case: battery 3790 J, fair 4491 J, because it ended 7.8 m
  low. Since both the cost and the metric price that height at η_ref, this is not a mismatch between
  them; it shows the energy MPC moving energy between battery and height, which the baseline doesn't.
- *Energy after the plan passes the goal.* The baseline spends 490-700 J on average here too (both
  have to fly the last stretch after the window first reaches past the goal), so this is not a gap
  specific to the energy MPC. With a perfect forecast the energy MPC spends the same or less; with
  errors it spends less in the headwind (184 vs 700 J) but more in still air (563 vs 489 J) and the
  tailwind (978 vs 627 J). In the headwind with a perfect forecast it is 0 J: the energy MPC glides
  the last stretch down from its extra height with the motor nearly off.
- *Near V_min.* Confirmed. In the tailwind with a perfect forecast the energy MPC spends 65 of its 78 s
  within 0.5 m/s of V_min (it plans at its floor V_min + 0.3 = 10.9 m/s, below the best-range 11.2 m/s
  the baseline tracks). In still air it drops to that floor in the last few seconds (visible in the Q7
  figure). This is what makes it fragile to tailwind gusts in Q6.
- *Final altitude error.* The energy MPC ends 2.4 m (still air) to 11.6 m (headwind) off the goal
  altitude with a perfect forecast, against 0 for the baseline: again the edge of the goal cone.

**vs prediction: partly confirmed.** The pricing matches. The expectation "battery ≈ fair" holds for the
baseline but not for the energy MPC.

## Q6. How much forecast error can it handle?

**Question.** The plan is built on the forecast. How does the saving change as the forecast gets worse,
and does either controller start failing?

**What was run** (`experiments/open_questions/q6_forecast_error.py`). Error kinds "scale" only, "added"
only, and "both"; sizes 0.5, 1, 2 times the default; seeds 1-5; plus a perfect forecast per case; plus
τ = 10 and 120 s for kind "both", size 1. Both controllers, 306 flights. In still air "added" and
"both" are the same flights (the scale part multiplies zero wind), and the table confirms they are
identical; they are listed once below.

**Figures.** `results/open_questions/q6/saving_vs_error.png` (saving against error size, one panel per
case, a line per kind), `results/open_questions/q6/saving_vs_tau.png` (saving against τ).

**Result** (`results/open_questions/q6/savings.csv`; mean saving %, then clean pairs and failures
baseline / energy). Perfect forecast: still air −0.17, headwind −1.40, tailwind +0.34, no failures.

| Kind | size | still air | headwind | tailwind |
|---|---|---|---|---|
| scale | 0.5 | (not flown) | −1.59 (5; 0/0) | +0.42 (5; 0/0) |
| scale | 1 | (not flown) | −1.43 (5; 0/0) | none (0; 4/4) |
| scale | 2 | (not flown) | +0.32 (4; 0/1) | none (0; 5/5) |
| added | 0.5 | −0.16 (5; 0/0) | −1.66 (5; 0/0) | −0.08 (5; 0/0) |
| added | 1 | −0.30 (5; 0/0) | −1.64 (5; 0/0) | −0.52 (5; 0/0) |
| added | 2 | −5.77 (3; 0/2) | −1.76 (4; 0/1) | +2.60 (3; 0/2) |
| both | 0.5 | = added | −1.87 (5; 0/0) | +0.23 (5; 0/0) |
| both | 1 | = added | −2.04 (4; 0/1) | none (0; 3/5) |
| both | 2 | = added | +0.77 (3; 0/2) | none (0; 5/5) |

τ sweep (kind "both", size 1):

| τ | still air | headwind | tailwind |
|---|---|---|---|
| 10 s | +0.57 (5; 0/0) | −1.14 (3; 0/2) | none (0; 5/5) |
| 30 s | −0.30 (5; 0/0) | −2.04 (4; 0/1) | none (0; 3/5) |
| 120 s | −1.31 (4; 0/1) | −2.43 (4; 0/1) | −0.63 (5; 0/0) |

In the headwind the sign is consistent: the mean is negative in 7 of the 9 error-size rows (−1.43% to
−2.04%) and in both τ rows (−1.14%, −2.43%), close to the perfect-forecast −1.40%, with no trend in
error size. These rows are not independent evidence: every error row reuses seeds 1-5, so the same
five wind histories recur; the deterministic perfect-forecast −1.40% is the anchor. The two positive headwind rows are size 2, kind "scale" (+0.32%) and "both" (+0.77%), each
from 3-4 pairs after 1-2 energy-MPC failures were dropped. Single seeds spread widely around these
means (headwind, kind "both", size 1, τ = 30 s: −4.38% to +0.58%, snippet C), so differences of 1-2%
between rows are within seed-to-seed noise, but the headwind's overall sign is not. In still air and
the tailwind the means at size ≤ 1 stay within ±0.6% of zero for τ = 30 s, and the τ = 10 and 120 s
rows there run from −1.31% to +0.57%. The large outliers are single seeds or
few pairs: still air, size 2, seed 4 at −19.5% (the energy MPC climbed to 139 m while the baseline used
only 3495 J), and tailwind added size 2 at +2.60% from 3 pairs.

**Failures.** Out of 153 flights each, the baseline failed 22 and the energy MPC 39. Every flight
reached the goal; all failures are limit breaches. These counts depend strongly on the breach
tolerance. Recounting from the `longest limit breach [s]` column (snippet H):

| breach must last longer than | baseline failures | energy MPC failures |
|---|---|---|
| 0.5 s (used throughout) | 22 | 39 |
| 1.0 s | 9 | 19 |
| 2.0 s | 0 | 3 |

Most failures are airspeed dips below V_min lasting 0.5-2 s: all 22 of the baseline's and 32 of the
energy MPC's 39. Only the three seed-2 dives at size 2 (still air "added" and "both", headwind
"both") breach a limit for more than 2 s. (These counts take the table as it is, so the
still-air "added" and "both" flights count twice: 2 of the energy MPC's 5 still-air failures are
repeats.)

- Baseline: all 22 in the tailwind, all airspeed below V_min.
- Energy MPC: 26 in the tailwind, 8 in the headwind and 5 in still air. Every failure includes an
  airspeed dip below V_min. Some flights also broke the altitude or climb-angle limit, all of them
  seed 2 (snippet F): at size 2 (τ = 30 s), kinds "added" and "both", it dove to 19 m with |γ| up to
  33-38° in still air and the headwind, and in the tailwind reached |γ| 43-44° (lowest 31-36 m); at
  size 1 with τ = 120 s it reached |γ| = 31° without nearing the floor, in the headwind (a failure)
  and in the tailwind (under 0.5 s, so not a failure).
  This repeats the reviewer's 12/1 observation (headwind, errors ×2, seed 2, dove to 19 m).
- The tailwind problem is shared: at scale error size 1 both controllers fail 4 of 5, at size 2 both
  fail 5 of 5. In the tailwind the best-range speed (11.2 m/s) is only 0.6 m/s above V_min, so gusts in
  the true wind push the airspeed under it. Some baseline breaches are just over the 0.5 s tolerance
  (longest 0.52-0.56 s at scale size 1), and at a 2 s tolerance the baseline would not fail at all
  (table above).

**λ under error.** Across all 153 energy-MPC flights of Q6 the λ plateau (same method as Q1, snippet D) stays at
8.848-8.902 J/m in the headwind, 4.958-4.994 in still air and 2.957-2.979 in the tailwind, while the
table value for each flight's true mean wind ranges 8.15-10.40, 4.88-5.66 and 2.75-3.30. The
correlation between the two is between −0.19 and 0.08 in each case: λ does not respond to the error.

**Answer.** The energy MPC saves nothing over the baseline at any error size or τ. In the headwind it
loses a small, consistent 1.1-2.4% (1.43-2.04% over the error sizes, 1.14% and 2.43% for τ = 10 and
120 s) that does not grow with error size: the same loss it has with a perfect forecast (−1.40%), so
it is not caused by the error (part of it is the climb seen in Q2). The two exceptions, +0.32% and
+0.77%, are size-2 rows from 3-4 pairs after failures were dropped. In still air and the tailwind
the means at size ≤ 1 are within ±0.6% of zero for τ = 30 s (−1.31% to +0.57% for the other τ). The
means above +0.6% are all size-2 rows built from 3-4 pairs (+0.77% headwind, +2.60% tailwind), and
−5.8% in still air at size 2 is one seed at −19.5%. What does change with error size is failures, and
the energy MPC fails more: it plans at a lower airspeed floor and uses height, which leaves less
margin when the true wind differs from the plan.

**vs prediction: confirmed** (no saving at any size, the headwind loss unchanged from the perfect
forecast, λ fixed by the forecast). Not predicted: the
energy MPC fails almost twice as often as the baseline (at the 0.5 s tolerance), and in the tailwind
both fail in 3-5 of 5 flights when the error has a scale part (kinds "scale" and "both") at size ≥ 1,
and with τ = 10 s. With added error only, or with τ = 120 s, the baseline never fails in the tailwind
(the energy MPC fails 2 of 5 only at added size 2).

## Q7. Does it stay stable?

**Question.** The energy MPC is an economic MPC, so the usual tracking-MPC stability argument does not
apply. Does it oscillate in steady conditions?

**What was run** (`experiments/open_questions/q7_stability.py`). Perfect forecast, each case, lag on and
off, both controllers. Over the second half of each flight (t ≥ half of that flight's own end time):
standard deviation of airspeed V and altitude z, and the number of oscillations in V (sign changes of
V minus its second-half mean, with a 0.05 m/s band so small chatter is not counted).

**Figure.** `results/open_questions/q7/stability.png`: V and z against time, lag on (solid) and off
(dashed).

**Result** (`results/open_questions/q7/table.csv`):

| Case | controller | lag | std V [m/s] | std z [m] | V oscillations | flight time [s] |
|---|---|---|---|---|---|---|
| still air | baseline | on / off | 0.00 / 0.00 | 0.00 / 0.00 | 0 / 0 | 120.3 / 120.3 |
| still air | energy | on / off | 0.40 / 0.41 | 0.46 / 0.49 | 1 / 1 | 121.9 / 122.0 |
| headwind | baseline | on / off | 0.00 / 0.00 | 0.00 / 0.00 | 0 / 0 | 168.3 / 168.3 |
| headwind | energy | on / off | 0.48 / 0.50 | 8.02 / 8.02 | 3 / 3 | 172.3 / 172.4 |
| tailwind | baseline | on / off | 0.00 / 0.00 | 0.00 / 0.00 | 0 / 0 | 77.0 / 77.1 |
| tailwind | energy | on / off | 0.07 / 0.07 | 1.35 / 1.33 | 1 / 1 | 77.5 / 77.6 |

All 12 flights reached the goal within limits. Lag-on and lag-off flights end at slightly different
times, so their "second half" windows differ, here by at most 0.1 s.

**Answer.** Neither controller oscillates. The baseline is flat. The energy MPC's second-half spread
comes from slow, one-way changes visible in the figure, not from wobble: in still air and the tailwind
it drops to its 10.9 m/s floor in the last few seconds; in the headwind it comes down from its 141 m
peak (at t = 130.6 s) and slows from 14.8 to 14.2 m/s and back while doing so, then slows to 12.2 m/s
at the goal (snippet E; 3 counted
swings in 86 s). Actuator lag makes almost no difference (std V changes by at most 0.03 m/s).

**vs prediction: confirmed.** Flat in steady wind; the only motion is the energy MPC's deliberate use of
height and speed.

---

## Follow-ups

**1. Option B: a measured-energy λ (proposal to the team; needs Ian's agreement).** Q1 and Q6 confirm
the design's prediction: λ settles at the forecast's value whatever the true wind is, and the energy
MPC saves nothing over the baseline in uniform wind with or without forecast error (in the headwind it
loses about the same 1.4% with or without error). That is the
expected result for the controller as built, since λ comes from the plan and the plan only knows the
forecast. The obvious next test is to give λ a way to see the real wind:

- Add an `EnergyMPC` option, **off by default**, that sets λ from the battery energy actually used per
  meter actually gained over the last few seconds of flight (with the same stored-energy credit at
  η_ref), instead of from the plan.
- Rerun Q1 and Q6 with it, and compare against the oracle in Q1 (which bounds what a correct λ could be
  worth: −1.38% vs −1.43% for the current update in the headwind, so expect a small effect on energy
  in uniform wind; the point is whether λ tracks the true wind and whether it changes the failure count).
- This changes Ian's controller, so it needs team (Ian's) agreement before anyone writes it.
- **Eric: this is the reminder you asked for.** Option A (as built) is done; decide whether to bring
  option B to the team.

**2. Vertical uniform wind** (`Uniform(wz=...)`): the other follow-up from the design, after these
horizontal tests.

**3. Raise with the team (found here, not fixes I am proposing to make myself):**

- *η_ref in the headwind.* Even the default 0.45 makes the energy MPC climb 41 m in a 6 m/s headwind
  and come back down (Q2, Q7). The fair-energy cost of this is part of its −1.4% there.
- *Tailwind airspeed margin.* Both controllers break V_min in gusty tailwind (Q1, Q4, Q6). The energy
  MPC plans at V_min + 0.3 m/s and the baseline's reference is only 0.6 m/s above V_min. A bigger
  margin would change the tailwind failure counts, and so would the 0.5 s breach tolerance, which the
  team should agree on: most failures are V_min dips of 0.5-2 s, and at 1 s the Q6 counts drop from
  39 / 22 (energy / baseline) to 19 / 9, at 2 s to 3 / 0.
- *Large errors.* At twice the default errors (kinds "added" and "both") the energy MPC (seed 2) dives
  to the 20 m floor in both still air and headwind; the baseline does not.

---

## Appendix: how the log-derived numbers were computed

Most numbers above are read straight from `results/open_questions/qN/table.csv` and `savings.csv`.
The ones below were computed from the cached flight logs or by combining table rows. Each snippet
runs from the repo root (`PYTHONPATH=.` set, after the Q1, Q6 and Q5 scripts have run); the output
shown is what it printed on 12/3. The plateau of λ is the median of the logged `lambda` over
20 s ≤ t ≤ 0.6 × the last control time.

**A. Q1 λ plateau, settle time, late rise and true-wind table value** (Q1 "Where λ settles").
`settle` is the first time after which λ stays within 2% of its plateau up to 0.6 × the flight time;
`rise` is the first t > 20 s with λ more than 2% above the plateau.

```python
import numpy as np
from experiments.open_questions.common import Flight, load_log
from energy_mpc.model.speed_to_fly import best_energy_per_meter as bepm
for case in ("still_air", "headwind", "tailwind"):
    for s in [None] + ([] if case == "still_air" else [1, 2, 3, 4, 5]):
        log = load_log(Flight(case=case, controller="energy", seed=s, kind="scale"))
        t, lam = np.asarray(log.ctrl["t"]), np.asarray(log.ctrl["lambda"])
        p = np.median(lam[(t >= 20) & (t <= 0.6 * t[-1])])          # plateau
        bad = np.where(abs(lam - p) > 0.02 * p)[0]
        settle = t[bad[bad < np.searchsorted(t, 0.6 * t[-1])][-1] + 1] if len(bad) else t[0]
        rise = t[(t > 20) & (lam > 1.02 * p)]
        wx = np.mean(log.w[:, 0])
        print(f"{case} seed={s} wx={wx:.2f} table={bepm(wx):.3f} plateau={p:.3f} "
              f"settle={settle:.1f} rise={f'{rise[0]:.1f}' if len(rise) else '-'} final={lam[-1]:.3f}")
```

```
still_air seed=None wx=0.00 table=5.107 plateau=4.961 settle=0.5 rise=- final=4.960
headwind seed=None wx=-6.00 table=9.162 plateau=8.851 settle=1.0 rise=133.5 final=9.404
headwind seed=1 wx=-5.58 table=8.760 plateau=8.854 settle=1.0 rise=130.0 final=9.358
headwind seed=2 wx=-5.82 table=8.985 plateau=8.853 settle=1.0 rise=134.5 final=9.343
headwind seed=3 wx=-6.48 table=9.699 plateau=8.853 settle=1.0 rise=142.5 final=9.474
headwind seed=4 wx=-5.74 table=8.912 plateau=8.851 settle=1.0 rise=129.5 final=9.480
headwind seed=5 wx=-6.26 table=9.457 plateau=8.852 settle=1.0 rise=127.5 final=9.217
tailwind seed=None wx=8.00 table=3.039 plateau=2.960 settle=1.0 rise=- final=2.996
tailwind seed=1 wx=7.95 table=3.047 plateau=2.958 settle=1.0 rise=66.0 final=2.969
tailwind seed=2 wx=7.90 table=3.056 plateau=2.962 settle=1.0 rise=60.5 final=2.940
tailwind seed=3 wx=8.75 table=2.926 plateau=2.963 settle=12.0 rise=- final=2.973
tailwind seed=4 wx=7.71 table=3.088 plateau=2.967 settle=0.5 rise=- final=2.958
tailwind seed=5 wx=7.30 table=3.155 plateau=2.957 settle=1.0 rise=- final=2.980
```

The oracle's λ values (8.744-9.685 headwind, 2.926-3.155 tailwind) are the `lam0` entries in the
`controller_kwargs` column of the oracle rows of `q1/table.csv`.

**B. Q1 tailwind, scale error: how much sooner "fixed 5.11" finishes** (seconds, seeds 1-5).

```python
import csv
rs = [r for r in csv.DictReader(open("results/open_questions/q1/table.csv"))
      if r["case"] == "tailwind" and r["seed"]]
T = {(r["variant"], r["seed"]): float(r["time [s]"]) for r in rs}
print([round(T["updating", s] - T["fixed 5.11", s], 2) for s in sorted({r["seed"] for r in rs})])
```

```
[3.64, 3.56, 3.26, 3.7, 4.14]
```

**C. Q6 per-seed savings** (headwind, "both", size 1, τ = 30 s, and every clean pair below −10%).
Prints (case, kind, size, τ, seed), saving %, energy-MPC altitude range, baseline fair energy [J].

```python
import csv
rs = list(csv.DictReader(open("results/open_questions/q6/table.csv")))
ok = lambda r: r["reached goal"] == "True" and r["within limits"] == "True"
key = lambda r: (r["case"], r["kind"], r["scale"], r["tau"], r["seed"])
base = {key(r): r for r in rs if r["controller"] == "baseline"}
for r in rs:
    b = base[key(r)]
    if r["controller"] == "energy" and r["seed"] and ok(r) and ok(b):
        sav = 100 * (1 - float(r["fair energy [J]"]) / float(b["fair energy [J]"]))
        if key(r)[:4] == ("headwind", "both", "1.0", "30.0") or sav < -10:
            print(key(r), f"{sav:+.2f}", r["altitude range [m]"], round(float(b["fair energy [J]"])))
```

```
('still_air', 'added', '2.0', '30.0', '4') -19.48 100-139 3495
('still_air', 'both', '2.0', '30.0', '4') -19.48 100-139 3495
('headwind', 'both', '1.0', '30.0', '2') +0.58 70-100 19019
('headwind', 'both', '1.0', '30.0', '3') -1.05 94-143 14306
('headwind', 'both', '1.0', '30.0', '4') -4.38 98-160 11157
('headwind', 'both', '1.0', '30.0', '5') -3.32 96-140 13214
```

**D. Q6 λ plateau against the true-wind table value, and their correlation** (all 153 energy flights).

```python
import csv, numpy as np
from experiments.open_questions.common import Flight, load_log
from energy_mpc.model.speed_to_fly import best_energy_per_meter as bepm
out = {}
for r in csv.DictReader(open("results/open_questions/q6/table.csv")):
    if r["controller"] != "energy": continue
    f = Flight(case=r["case"], controller="energy", seed=int(float(r["seed"])) if r["seed"] else None,
               scale=float(r["scale"]), kind=r["kind"], tau=float(r["tau"]))
    log = load_log(f); t, lam = np.asarray(log.ctrl["t"]), np.asarray(log.ctrl["lambda"])
    p = np.median(lam[(t >= 20) & (t <= 0.6 * t[-1])])
    out.setdefault(r["case"], []).append((p, bepm(np.mean(log.w[:, 0]))))
for case, v in out.items():
    a = np.array(v)
    print(case, len(a), "plateau %.3f-%.3f" % (a[:, 0].min(), a[:, 0].max()),
          "true-wind table %.2f-%.2f" % (a[:, 1].min(), a[:, 1].max()), "corr %.2f" % np.corrcoef(a.T)[0, 1])
```

```
still_air 41 plateau 4.958-4.994 true-wind table 4.88-5.66 corr 0.08
headwind 56 plateau 8.848-8.902 true-wind table 8.15-10.40 corr -0.11
tailwind 56 plateau 2.957-2.979 true-wind table 2.75-3.30 corr -0.19
```

**E. Q7 headwind energy MPC: altitude peak and airspeed in the second half** (perfect forecast, lag on).

```python
import numpy as np
from experiments.open_questions.common import Flight, load_log
log = load_log(Flight(case="headwind", controller="energy", kind="scale"))
t, z, V = np.asarray(log.t), log.s[:, 1], log.s[:, 2]
w = lambda a, b: (t >= a) & (t < b)
tp = t[np.argmax(z)]
print(f"peak z {z.max():.1f} m at t {tp:.1f}; V climbing (t {t[-1]/2:.1f}-{tp:.1f}) {V[w(t[-1]/2, tp)].min():.2f}-{V[w(t[-1]/2, tp)].max():.2f}")
print(f"V min in descent (t {tp:.0f}-150) {V[w(tp, 150)].min():.2f}; V max t 150-162 {V[w(150, 162)].max():.2f}; final V {V[-1]:.2f}")
```

```
peak z 141.1 m at t 130.6; V climbing (t 86.2-130.6) 14.45-14.78
V min in descent (t 131-150) 14.19; V max t 150-162 14.81; final V 12.22
```

**F. Q6 flights with any time below 20 m or above 30° |γ|** (the seed-2 dives).

```python
import csv
for r in csv.DictReader(open("results/open_questions/q6/table.csv")):
    if float(r["time below Z_MIN [s]"]) > 0 or float(r["time |gamma| over max [s]"]) > 0:
        print(r["case"], r["controller"], r["kind"], r["scale"], r["tau"], "seed", r["seed"],
              "alt", r["altitude range [m]"], "max|g| %.0f" % float(r["max |gamma| [deg]"]))
```

```
still_air energy added 2.0 30.0 seed 2 alt 19-100 max|g| 38
still_air energy both 2.0 30.0 seed 2 alt 19-100 max|g| 38
headwind energy added 2.0 30.0 seed 2 alt 19-100 max|g| 33
headwind energy both 2.0 30.0 seed 2 alt 19-100 max|g| 37
headwind energy both 1.0 120.0 seed 2 alt 48-100 max|g| 31
tailwind energy added 2.0 30.0 seed 2 alt 31-100 max|g| 43
tailwind energy both 2.0 30.0 seed 2 alt 36-100 max|g| 44
tailwind energy both 1.0 120.0 seed 2 alt 51-100 max|g| 31
```

Whether each of these counts as a failure (breach longer than 0.5 s) is in the `within limits` column;
all except the tailwind τ = 120 s flight failed.

**G. Q5 distinct flights, per-row counts and the Q5 table** (de-duplication key: (`case`, `label`)).
Prints rows, distinct flights, default-controller flights and the count per (controller, case,
perfect forecast?); then, per row of the Q5 table, the flight count, mean (and max) of
|battery − fair| / fair, mean time near V_min and mean energy after the plan passes the goal.

```python
import csv, collections
rows = list(csv.DictReader(open("results/open_questions/q5/table.csv")))
uniq = {(r["case"], r["label"]): r for r in rows}
n = collections.Counter((r["controller"], c, "perfect" in l) for (c, l), r in uniq.items() if "_k-" not in l)
print(len(rows), len(uniq), sum(n.values()), sorted(n.items()))
grp = collections.defaultdict(list)                    # the Q5 table's rows
for (c, l), r in uniq.items():
    if "_k-" not in l:
        grp[("perfect" if "perfect" in l else "error", r["controller"], c)].append(r)
order = {"perfect": 0, "error": 1, "baseline": 0, "energy": 1, "still_air": 0, "headwind": 1, "tailwind": 2}
for k in sorted(grp, key=lambda k: [order[x] for x in k]):
    rs = grp[k]
    rel = [abs(float(r["battery energy [J]"]) - float(r["fair energy [J]"])) / float(r["fair energy [J]"])
           for r in rs]
    mean = lambda col: sum(float(r[col]) for r in rs) / len(rs)
    print(*k, len(rs), f"|bat-fair|/fair mean {100 * sum(rel) / len(rs):.1f}% max {100 * max(rel):.1f}%",
          f"near V_min {mean('time near V_min [s]'):.1f} s",
          f"after goal {mean('energy after plan passes goal [J]'):.0f} J")
```

```
380 351 306 [(('baseline', 'headwind', False), 55), (('baseline', 'headwind', True), 1), (('baseline', 'still_air', False), 40), (('baseline', 'still_air', True), 1), (('baseline', 'tailwind', False), 55), (('baseline', 'tailwind', True), 1), (('energy', 'headwind', False), 55), (('energy', 'headwind', True), 1), (('energy', 'still_air', False), 40), (('energy', 'still_air', True), 1), (('energy', 'tailwind', False), 55), (('energy', 'tailwind', True), 1)]
perfect baseline still_air 1 |bat-fair|/fair mean 0.1% max 0.1% near V_min 0.0 s after goal 524 J
perfect baseline headwind 1 |bat-fair|/fair mean 1.8% max 1.8% near V_min 0.0 s after goal 590 J
perfect baseline tailwind 1 |bat-fair|/fair mean 2.2% max 2.2% near V_min 0.0 s after goal 498 J
perfect energy still_air 1 |bat-fair|/fair mean 0.7% max 0.7% near V_min 6.1 s after goal 314 J
perfect energy headwind 1 |bat-fair|/fair mean 6.1% max 6.1% near V_min 0.0 s after goal 0 J
perfect energy tailwind 1 |bat-fair|/fair mean 15.6% max 15.6% near V_min 65.3 s after goal 491 J
error baseline still_air 40 |bat-fair|/fair mean 2.1% max 11.1% near V_min 0.0 s after goal 489 J
error baseline headwind 55 |bat-fair|/fair mean 1.5% max 3.9% near V_min 0.0 s after goal 700 J
error baseline tailwind 55 |bat-fair|/fair mean 3.1% max 8.0% near V_min 19.5 s after goal 627 J
error energy still_air 40 |bat-fair|/fair mean 8.6% max 37.2% near V_min 4.9 s after goal 563 J
error energy headwind 55 |bat-fair|/fair mean 5.2% max 12.7% near V_min 2.1 s after goal 184 J
error energy tailwind 55 |bat-fair|/fair mean 13.0% max 48.9% near V_min 30.1 s after goal 978 J
```

**H. Q6 failure counts at other breach tolerances** (Q6 "Failures"). A flight fails if it misses the
goal or its longest limit breach exceeds the tolerance; at 0.5 s this reproduces the `within limits`
column. The last line counts failures that are only V_min dips lasting at most 2 s.

```python
import csv
rs = list(csv.DictReader(open("results/open_questions/q6/table.csv")))
for tol in (0.5, 1.0, 2.0):
    fails = lambda r: r["reached goal"] != "True" or float(r["longest limit breach [s]"]) > tol
    print(f"tolerance {tol} s:", {c: sum(fails(r) for r in rs if r["controller"] == c)
                                  for c in ("baseline", "energy")})
bad = [r for r in rs if r["within limits"] != "True"]
vmin = [r for r in bad if float(r["longest limit breach [s]"]) <= 2.0
        and float(r["time below Z_MIN [s]"]) == 0 and float(r["time |gamma| over max [s]"]) == 0]
print("V_min-only failures with breach 0.5-2 s:",
      {c: f"{sum(r['controller'] == c for r in vmin)} of {sum(r['controller'] == c for r in bad)}"
       for c in ("baseline", "energy")})
```

```
tolerance 0.5 s: {'baseline': 22, 'energy': 39}
tolerance 1.0 s: {'baseline': 9, 'energy': 19}
tolerance 2.0 s: {'baseline': 0, 'energy': 3}
V_min-only failures with breach 0.5-2 s: {'baseline': '22 of 22', 'energy': '32 of 39'}
```
