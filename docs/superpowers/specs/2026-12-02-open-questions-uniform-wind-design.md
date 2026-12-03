# Design: testing the energy MPC's open questions in uniform horizontal wind

Date: 2026-12-02. Owner: Eric Lee. Branch: `eric/uniform-wind-tests` (from `controllers`, commit 40bfba7).

## Intent

`docs/model_and_mpc.md` ("Open questions to test", under "Energy-aware MPC") lists seven questions
about the energy MPC, each with a reason it might fail and a suggested test. Eric's part of the
project is **uniform horizontal wind** (case 2, 6 m/s headwind; case 3, 8 m/s tailwind). This work
answers all seven questions in those conditions, with still air (case 1) as the reference, and
produces figures and numbers for the report (due 12/15; results frozen 12/10).

Other teammates cover questions 3 (window length) and 4 (goal reliability) with rising air and goal
altitude. They are included here anyway, for completeness, even where the answer is expected to be
trivial in uniform wind.

## What uniform wind predicts (the yardstick for every test)

Steady horizontal wind changes only ground speed, so the ideal flight is "hold altitude at the best
range speed". From the project's own model (`energy_mpc/model/speed_to_fly.py`), holding 100 m:

| Wind | Best airspeed | Energy per meter of ground | 1.5 km trip |
|---|---|---|---|
| 7.2 m/s headwind (6 + 20% scale error) | 15.6 m/s | 10.5 J/m | 15.8 kJ |
| 6 m/s headwind (case 2) | 14.8 m/s | 9.2 J/m | 13.7 kJ |
| still air (case 1) | 12.35 m/s | 5.1 J/m | 7.7 kJ |
| 8 m/s tailwind (case 3) | 11.2 m/s | 3.0 J/m | 4.6 kJ |

The baseline already tracks these speeds (for the forecast wind). So **with a perfect forecast the
energy MPC can at best tie the baseline in cases 1-3**; a tie is the correct result.

**Forecast error does not help the energy MPC as built.** λ is updated from the *plan*
(`EnergyMPC._after_solve`: planned energy used minus credit, over planned gain), and the plan is
rolled out on the forecast-only model. So under forecast error λ settles near the *forecast* wind's
value (9.2 J/m in a 6 m/s headwind forecast), not the true wind's; the energy MPC is as blind to the
error as the baseline. Both correct only through re-planning from the measured state. Expected
result: little or no saving in uniform wind, at any error size. Confirming (or refuting) this is the
point of questions 1 and 6. Prior runs (reviewer, 12/1): in the headwind with errors ×2 (seed 2) the
energy MPC lost 6.5% and dove to 19 m altitude.

## Goals

- One runnable script per open question, reproducible by any teammate with one command.
- For each question: a figure, a results table, and a one-paragraph answer usable in the report.
- Report any limit breaches (altitude, climb angle, airspeed), not only energy.

## Non-goals

- Vertical uniform wind (`Uniform(wz=...)`): later, as a separate piece of work.
- Changing the controllers' design or tuning to make them win. If a test exposes a problem (e.g. λ
  misbehaving), record it and raise it with the team; fixes are a separate change.
- Rising-air, sinking-air, goal-altitude and mixed cases (other teammates).
- A "measured-energy λ" variant (λ from battery energy actually used per meter actually gained).
  Eric chose to test the controller as built first (option A); this variant (option B) is a
  follow-up, see "Follow-ups".

## Anti-goals (would make this a failure even if it runs)

- Reporting a "saving" from a flight that did not reach the goal or broke a limit.
- Results that can't be reproduced from the committed code (hand-edited numbers, notebook state).
- Editing Ian's files beyond the small, additive changes listed below.

## Constraints

- Python + CasADi/IPOPT as in the repo. On Eric's Windows machine casadi 3.6.7 is needed (3.8.2's
  IPOPT DLL is blocked by Windows Application Control); Jupyter is not installed.
- Each flight takes roughly 20-60 s; the machine has 16 cores.
- Runs are saved under `results/` (not in git). Code and the written findings are in git.
- Team workflow: own branch, pull request, teammate review before merging to `main`. This branch
  builds on the unmerged `controllers` branch, so it is merged after it (or rebased).

## Approaches considered

| Approach | Trade-off | |
|---|---|---|
| **A. One script per question** in `experiments/open_questions/` | Easy to rerun one question, easy to review, maps to report paragraphs; some repeated code (kept small by a shared helper) | **Chosen** by Eric |
| B. Jupyter notebook | Inline plots; but Jupyter won't install here, messy git diffs, hard for teammates to rerun one question | Rejected |
| C. Extend `experiments/sweep.py` | Reuses caching and parallel runs; but bends Ian's case-7 tool to unrelated questions | Rejected (its parallel runner may still be reused) |

## Design

### Files

```
experiments/open_questions/
    common.py          shared: case list, parallel runner with cache, uniform-wind reference
                       numbers, table/figure saving, limit-breach summary
    q1_lambda.py       q2_eta_ref.py   q3_window.py   q4_goal.py
    q5_cost_metric.py  q6_forecast_error.py   q7_stability.py
results/open_questions/qN/      figures (.png), table.csv, runs (not in git)
docs/open_questions_uniform_wind.md   written findings, one section per question (in git)
```

Each script: `python -m experiments.open_questions.q1_lambda [--workers 8] [--fresh]`. Flights are
cached by a path that includes every setting that differs (controller kwargs, τ, seed, scale, kind,
case kwargs), so reruns are fast and a changed setting never reuses a stale run.

### Small additions to existing code (additive; each with a test)

1. **τ option.** `fly(..., tau=30.0)` passes τ to `error_model`; τ goes into the run path label when
   it differs from 30 s; `run_case.py` gets `--tau`. (`sweep.py` left alone.)
2. **Limit-breach metrics** in `analysis/metrics.py`: time below `Z_MIN`, time above `Z_MAX`, time
   with |γ| > `GAMMA_MAX`, time below `V_MIN` (exists), the longest continuous stretch past each
   limit, and `within limits`: true unless some limit is exceeded continuously for longer than one
   control step (0.5 s). Uses the real limits on the simulated state, not the plan's slack.
   *(Builder's call: the 0.5 s tolerance, so that brief dips from actuator lag don't fail a flight.)*
3. **Goal override for uniform cases.** `headwind()` / `tailwind()` / `still_air()` accept an
   optional `goal_dz` (goal altitude change, m) so question 4 can move the goal. Default unchanged.

Progress-constraint activity (question 1) is computed from the logged `gain_plan`: a step counts as
"active" when the planned gain is within 0.5 m of `DD_MIN` and the cap was not relaxed. No controller
change.

### Fair comparison rule (all scripts)

A flight **fails** if it did not reach the goal or is not `within limits`. Every table shows, per
controller, the number of failures, and the fair-energy saving computed over pairs where both
flights are clean. A failure counts against its controller: pairs are never dropped silently, since
dropping the energy MPC's breaching flights would flatter its mean saving.
*(Builder's call, made to avoid that bias.)*

### The seven tests

Cases: still air (1), headwind 6 m/s (2), tailwind 8 m/s (3), with actuator lag on (the default),
unless stated. "Errors" means `ErrorModel` defaults (σ_ε = 0.2, σ_e = 0.5/0.3 m/s, τ = 30 s) at
scale 1, seeds 1-5.

| # | Question | Runs | Measures and pass/fail expectation |
|---|---|---|---|
| 1 | Does the λ update work? | Energy MPC variants: λ updating (as built); λ fixed at 5.11 (still-air value); λ fixed at the **forecast** wind's table value (9.2 / 5.1 / 3.0); and an **oracle**: λ fixed at the table value for the flight's time-averaged true wind (from `Log.w`, one value per seed, via `speed_to_fly`). Perfect forecast and scale-only errors; plus baseline. | λ over time against the forecast and true-wind table values; settling time; % of steps with the progress constraint active; fair energy of each variant. Expect λ to settle near the **forecast** value, even when the true wind differs; the oracle shows what perfect wind knowledge would be worth. *(Oracle and forecast-value variants: builder's call.)* |
| 2 | Sensitivity to η_ref | η_ref = 0.35, 0.45 (default), 0.6; perfect forecast | Altitude drift (max |z − 100|), battery energy, fair energy at the default η_ref (0.45) **and** at the run's own η_ref. Expect level flight for all three; drift means η_ref distorts the cost. |
| 3 | Is a 10 s window long enough? | N = 10, 20 (default), 40; perfect forecast | Fair energy, solve time mean/max. Expect little energy difference (wind ahead = wind here); solve time grows with N. |
| 4 | Does it reach the goal reliably? | Goal at +30 m and −30 m relative to start (`goal_dz`), perfect forecast and errors | Reached goal, final distance and altitude error, within limits. Expect all reach the goal. |
| 5 | Does the cost match the metric? | Reuses runs from 1, 2 and 6 | Battery vs fair energy per flight; final altitude error; time within 0.5 m/s of V_min; energy spent after the plan first passes the goal. Expect battery ≈ fair (little height change). |
| 6 | How much forecast error can it handle? | Kinds: scale only, added only, both; scales 0, 0.5, 1, 2; seeds 1-5. τ sweep: 10, 30, 120 s for kind "both", scale 1. Both controllers. | Fair energy saved vs baseline (mean and per seed) against error size; failures per controller; limit breaches. Expectation: near zero saving at every size (see "What uniform wind predicts"); the headline is whether that holds, and whether either controller starts failing as errors grow. |
| 7 | Does it stay stable? | Perfect forecast, lag on and off | Std of airspeed and altitude over the second half of the flight; count of oscillations in V. Expect flat; any wobble is the controller's. |

Rough run count: about 300 flights, about 2 hours on 8 workers. Question 6 is most of it.

### Output per question

- `results/open_questions/qN/table.csv`: one row per flight (settings + all metrics).
- One or two figures (e.g. q1: λ vs time per case with the table value as a dashed line; q6:
  saving vs error size, one panel per case and kind; q7: V and z vs time).
- Printed summary at the end of each script.
- Findings written up by hand in `docs/open_questions_uniform_wind.md` after the runs.

## Follow-ups

- **Option B, measured-energy λ** (Eric, 12/2: "test A first, circle back to B if needed"). If
  questions 1 and 6 confirm that λ ignores forecast error, propose to the team an `EnergyMPC` option
  (off by default) that sets λ from the battery energy actually used per meter actually gained over
  the last few seconds, and rerun questions 1 and 6 with it. Needs team agreement: it changes Ian's
  controller design.
- Vertical uniform wind (`Uniform(wz=...)`), after the horizontal tests.

## Left to the builder

- Exact figure layouts and colours (follow `analysis/plots.py` style).
- How `common.py` reuses `sweep.py`'s parallel runner (import vs. a small copy).
- Oscillation-count method for question 7.
- Order of work, as long as the three code additions land (with tests) before the scripts use them.
