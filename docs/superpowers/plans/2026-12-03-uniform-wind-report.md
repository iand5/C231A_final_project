# Uniform-Wind Report (rerun on `main`) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Rerun the 7 open questions with the three controllers on `main` for steady horizontal and vertical wind, explain the odd behaviours, and publish two team PDFs that mirror Yuki's still-air summary and report.

**Architecture:** The existing `experiments/open_questions/` scripts are ported to `flightlab` and to a controller list (two baselines + energy) kept in `common.py`. Two vertical cases are added to `flightlab/wind/cases.py`. A `why` script backs the "why" section with tests. A figures script turns result tables and logs into report figures. LaTeX sources in `reports/uniform_wind/` build `summary.pdf` and `report.pdf`.

**Tech Stack:** Python 3, CasADi 3.6.7 / IPOPT, numpy, matplotlib, pytest; LaTeX (tectonic or MiKTeX) for the PDFs.

**Spec:** `docs/superpowers/specs/2026-12-03-uniform-wind-report-design.md` (builds on `docs/superpowers/specs/2026-12-02-open-questions-uniform-wind-design.md`).

## Global Constraints

- Python: `C:/Users/leema/AppData/Local/Temp/claude/cae0c8e39d7d0703/fef7f972-9097-4450-91f1-0db97e06bf22/scratchpad/venv/Scripts/python.exe` (casadi 3.6.7; 3.8.2's IPOPT DLL is blocked on this machine). Run everything from the repo root `C:\Users\leema\C231A_final_project`.
- Package is `flightlab` (not `energy_mpc`).
- Controllers, exact names: `Baseline_zero_wind_optimized`, `Baseline_wind_optimized`, `energy`. Savings are reported against **each** baseline separately.
- A flight **fails** if it did not reach the goal, is not `within limits` (0.5 s tolerance), or has an `error`. Failures are counted per controller; savings only over pairs where both are clean. Perfect-forecast and forecast-error flights are never pooled.
- Core cases (all 7 questions): `still_air`, `headwind` (6 m/s), `tailwind` (8 m/s), `rising_uniform` (wz = 0.5), `sinking_uniform` (wz = 0.5). Extra cases (perfect forecast + kind "both", scale 1, seeds 1-5, in Q1 perfect-only, Q5, Q6): `headwind_light`, `tailwind_light`, `rising_uniform` wz = 1.0, `sinking_uniform` wz = 1.0.
- Seeds 1-5 (Q4: seeds 1-3). Error defaults: σ_ε = 0.2, σ_e = 0.5/0.3 m/s, τ = 30 s.
- Edits to Ian's files are additive only: new case functions, new options whose defaults keep old behaviour.
- `results/` is git-ignored. `reports/uniform_wind/` (sources, figures, built PDFs) is committed.
- Do not push, open PRs or change remote state. The controller session handles that.
- Commits end with `Co-Authored-By: <your model> <noreply@anthropic.com>`.

## Review Focus

1. A flight that crashed (`error` set, no metrics) must count as a failure for its own controller and must not crash any table, savings or figure code. Pinned in Task 1 (`test_savings_error_row_counts_as_failure`).
2. A missing baseline flight for a seed counts as that baseline's failure, separately for each baseline. Pinned in Task 1 (`test_savings_missing_one_baseline`).
3. In steady rising air at 1 m/s the table λ is 0 J/m. A fixed λ of 0 removes the reason to make progress, so table λ must be clipped into `LAMBDA_RANGE` (1-30 J/m). Pinned in Task 1 (`test_table_lambda_clipped`).
4. The same case with different `case_kwargs` (wz 0.5 vs 1.0) must get different cache paths, or one result silently overwrites the other. Pinned in Task 1 (`test_case_kwargs_change_path`).
5. Scale errors must act on a vertical forecast (the scale part multiplies wz too), or the vertical Q6 "scale" rows silently equal perfect forecast. Pinned in Task 1 (`test_scale_error_acts_on_vertical_wind`).

---

### Task 1: `common.py` on `flightlab`, three controllers, vertical cases

**Files:**
- Modify: `flightlab/wind/cases.py` (add two functions, register them in `CASES`)
- Modify: `experiments/open_questions/common.py`
- Modify: `tests/test_open_questions.py` (imports and the tests listed below; keep the existing common-helper tests passing, updated for the controller names)

**Interfaces:**
- Produces (`flightlab/wind/cases.py`): `rising_uniform(wz=0.5, goal_dz=0.0) -> Case` named `"rising_uniform"`, forecast `WindField(Uniform(wz=wz))`, description `f"Steady {wz:g} m/s rising air."`. `sinking_uniform(wz=0.5, goal_dz=0.0) -> Case` named `"sinking_uniform"`, forecast `Uniform(wz=-wz)`, description `f"Steady {wz:g} m/s sinking air."`. Both use the existing `_uniform_goal` helper, so a nonzero goal_dz adds the goal before the final period.
- Produces (`common.py`):
  - `BASELINES = ("Baseline_zero_wind_optimized", "Baseline_wind_optimized")`, `ENERGY = "energy"`, `CONTROLLERS = BASELINES + (ENERGY,)`
  - `CORE_CASES = ("still_air", "headwind", "tailwind", "rising_uniform", "sinking_uniform")`
  - `EXTRA_CASES = (("headwind_light", ()), ("tailwind_light", ()), ("rising_uniform", (("wz", 1.0),)), ("sinking_uniform", (("wz", 1.0),)))`. These are `(case, case_kwargs)` pairs.
  - `forecast_wind(case: str, case_kwargs: tuple = ()) -> tuple[float, float]`: (wx, wz) of the case's forecast at the start point. Replaces `FORECAST_WX`.
  - `table_lambda(wx: float, wz: float) -> float`: `best_energy_per_meter(wx, wz)` clipped into `flightlab.mpc.energy.LAMBDA_RANGE`.
  - `case_title(case: str, case_kwargs: tuple = ()) -> str`: short display name, e.g. `"headwind 6 m/s"`, `"rising 1 m/s"`. Used by tables and figures.
  - `clean_savings(rows, group_by, baseline: str) -> list[dict]`: same rule as today, against the named baseline. Each output row gains `"vs": baseline`.
  - `savings_all(rows, group_by) -> list[dict]`: `clean_savings` for each of `BASELINES`, concatenated.
  - `failed(row)` stays. It must return True for an error row that has no metric keys.
  - All `energy_mpc` imports become `flightlab`.

- [ ] **Step 1: Write the failing tests** in `tests/test_open_questions.py`:
  - `test_vertical_cases`: `get("rising_uniform").forecast(0, 100)` has wz 0.5 and wx 0; `sinking_uniform(wz=1.0)` has wz −1.0; `rising_uniform(goal_dz=-30).goal[1] == 70`; both names are in `CASES`.
  - `test_forecast_wind`: `forecast_wind("headwind") == (-6.0, 0.0)`, `forecast_wind("rising_uniform", (("wz", 1.0),)) == (0.0, 1.0)`, `forecast_wind("still_air") == (0.0, 0.0)`.
  - `test_table_lambda_clipped`: `table_lambda(0, 1.0) == 1.0` (the lower bound of LAMBDA_RANGE); `abs(table_lambda(-6, 0) - 9.2) < 0.1`.
  - `test_case_kwargs_change_path`: `Flight("rising_uniform", ENERGY).path() != Flight("rising_uniform", ENERGY, case_kwargs=(("wz", 1.0),)).path()`.
  - `test_scale_error_acts_on_vertical_wind`: fly `rising_uniform` with `Baseline_wind_optimized`, seed 1, kind "scale", scale 1, `t_end=5`, `save=False`. The logged true wz differs from 0.5 by more than 1e-3 at some step.
  - `test_savings_vs_each_baseline`: rows for 2 seeds with both baselines and energy. `savings_all` returns 2 rows (one per `vs`) with the correct means.
  - `test_savings_missing_one_baseline`: seed 2 has no `Baseline_zero_wind_optimized` row. vs zero-wind gives 1 baseline failure and 1 clean pair; vs wind-optimized gives 0 failures and 2 pairs.
  - `test_savings_error_row_counts_as_failure`: an energy row `{..., "error": "RuntimeError: x"}` with no metric keys counts as 1 energy failure and does not raise.

- [ ] **Step 2: Run** `python -m pytest tests/test_open_questions.py -q`. Expected: the new tests FAIL (import or name errors).

- [ ] **Step 3: Implement** the case functions and the `common.py` interfaces above. Keep `Flight`, `run_all`, caching and `from_row` unchanged apart from imports.

- [ ] **Step 4: Run** `python -m pytest tests/test_mpc.py tests/test_wind.py tests/test_open_questions.py -q`. Expected: the Task 1 tests PASS. Script-specific tests may still fail; Task 2 fixes them. List them in your report.

- [ ] **Step 5: Commit** `git commit -m "Open questions: flightlab, three controllers, steady vertical-wind cases"`.

### Task 2: Port q1-q7 to three controllers and the new case sets

**Files:**
- Modify: `experiments/open_questions/q1_lambda.py` … `q7_stability.py`
- Modify: `tests/test_open_questions.py` (script tests: flight sets and summaries)

**Interfaces:**
- Consumes: everything Task 1 produces.
- Produces: each script writes `results/open_questions/qN/table.csv` with one row per flight and the column `controller` set to one of `CONTROLLERS`. Every savings file has the column `vs`. Q6 also writes `q6/failures_by_tolerance.csv`, with columns `case`, `controller`, `tolerance [s]` (0.5, 1, 2) and `failures`, computed from the logs' longest limit breach. The `--quick` flag still works for every script: headwind, seed 1, `t_end = QUICK_T_END`.

Flight sets. "All three" means `CONTROLLERS`. "Core" and "extra" are as in Global Constraints.

| Script | Flights |
|---|---|
| q1 | Core: both baselines, plus energy variants `updating`, `fixed 5.11`, `fixed forecast` (λ = `table_lambda(*forecast_wind(...))`), each with a perfect forecast and kind "scale" scale 1 seeds 1-5. Still air has no scale flights. Oracle: λ fixed at `table_lambda` of the flight's time-averaged true (wx, wz), one per seed, from the `updating` error flights. Extra: perfect forecast, all three controllers. |
| q2 | Core, perfect forecast: energy with η_ref ∈ {0.35, 0.45, 0.6}, plus both baselines |
| q3 | Core, perfect forecast: all three at N ∈ {10, 20, 40} |
| q4 | Core, goal_dz ∈ {+30, −30}, perfect forecast and kind "both" scale 1 seeds 1-3, all three |
| q5 | No new flights. Reads q1, q2 and q6 tables, including the extras. |
| q6 | Core wind cases: kinds {scale, added, both} × scales {0.5, 1, 2} × seeds 1-5, plus a perfect forecast, plus τ ∈ {10, 120} for kind "both" scale 1. Still air: kind "added" only, plus τ. Extra: perfect forecast plus kind "both" scale 1 seeds 1-5. All three controllers throughout. |
| q7 | Core, perfect forecast, lag on and off, all three |

Group keys keep the "never pool" rule: q1 (`case`, `case_kwargs`, `forecast`); q3 (`case`, `variant`); q4 (`case`, `goal_dz`, `forecast`); q6 (`case`, `case_kwargs`, `kind`, `scale`, `tau`).

Figures keep today's layout with one more controller colour, using `analysis.plots.color(name)`, and one panel per core case. q1's λ figure draws the forecast table value and the oracle range as dashed lines.

- [ ] **Step 1: Update the script tests** so each `flights()` set matches the table above. Assert the exact counts: q2 25, q3 45, q7 30, q4 120. For q6, assert that per wind core case the set holds 3 × 3 × 5 × 3 + 3 + 2 × 5 × 3 = 168 flights, and that no still-air flight has kind "scale". Keep the existing summary tests, updated for `vs`.
- [ ] **Step 2: Run** `python -m pytest tests/test_open_questions.py -q`. Expected: the updated tests FAIL.
- [ ] **Step 3: Implement** the port.
- [ ] **Step 4: Run** the tests. Expected: all PASS. Then run each script with `--quick --workers 6`. Expected: each exits 0 with `0 errors` and writes its table and figures.
- [ ] **Step 5: Commit** `git commit -m "Open questions: q1-q7 with both baselines, vertical and extra cases"`.

### Task 3: Full runs (run by the controller session, not a subagent)

- [ ] **Step 1:** Move the old cache aside: `mv results/open_questions results/open_questions_v1` (kept, not deleted). Then run, in order, `q1 q2 q3 q4 q7 q6 q5`, each `--workers 14 --fresh`, logging to `results/open_questions/full_run.log`. Expected: each prints `0 errors`, or failures that are recorded as flight failures.
- [ ] **Step 2:** Record in the ledger the flight counts, the wall time and any errors. No commit (results are git-ignored).

### Task 4: The "why" investigations

**Files:**
- Create: `experiments/open_questions/why.py`, with one function per investigation and `main()` writing `results/open_questions/why/<item>.csv` and `.png`
- Test: `tests/test_open_questions.py` (pure helpers only)

**Interfaces:**
- Consumes: the Task 3 cached logs (via `Flight(...).path()`) and `flightlab.model.trim.eta_ref(V, dt)`.
- Produces: `python -m experiments.open_questions.why [--workers N]`, which writes one CSV and one figure per item, and `why/summary.md` with the measured numbers, one short paragraph per item.

Investigate each item with a test that could prove the hypothesis wrong, and report what the numbers show, including "hypothesis wrong":
1. **η_ref and the headwind/sinking-air altitude drift.** Find the throttle that holds level flight at each core case's best speed. Compute the marginal efficiency `eta_ref(V, dt)` there. Rerun the energy MPC, perfect forecast, with η_ref set to that value. Report the altitude drift and fair energy before and after (the fair energy still uses 0.45).
2. **λ below the table value.** From the perfect-forecast `updating` logs, compute the plan's own energy per meter, `(E_used − E_credit)/(d0 − dN)`, from the logged plan. Compare it with the table value per case, and with Yuki's still-air 4.96 vs 5.11 (3% low).
3. **Time near V_min in the tailwind and in rising air.** Find when the speed first comes within 0.5 m/s of V_min and when the window end first passes the goal distance. Report whether the slow flight starts at the goal-window moment or comes from the best speed sitting near the planning limit V_min + 0.3.
4. **One vertical-wind behaviour,** picked from the Task 3 results: the most surprising energy-MPC behaviour in `rising_uniform` or `sinking_uniform` (e.g. climbing on free lift and selling it later). State the pick and why in the report.

- [ ] **Step 1:** Write tests for the pure helpers (level-flight throttle at a speed and wind; plan energy per meter from a synthetic plan; first-crossing time). Run them and expect FAIL.
- [ ] **Step 2:** Implement the helpers and `main()`. Run the tests and expect PASS. Then run `python -m experiments.open_questions.why --workers 14`, expecting exit 0 and four CSV+PNG pairs plus `summary.md`.
- [ ] **Step 3: Commit** `git commit -m "Open questions: why investigations"`.

### Task 5: Report figures

**Files:**
- Create: `analysis/uniform_wind_figures.py`. Running `python -m analysis.uniform_wind_figures` writes PNGs into `reports/uniform_wind/figures/` and `reports/uniform_wind/summary.csv`, with every metric of every flight from all q-tables.
- Test: `tests/test_open_questions.py` (one smoke test on a tiny synthetic table, for the table-to-figure helpers only)

**Interfaces:**
- Consumes: `results/open_questions/q*/table.csv`, the savings CSVs, `why/*.csv` and the cached logs.
- Produces these figures. Names are fixed, because Task 6 includes them by name:
  - `run_<case>.png`: the standard `analysis.plots.plot_run` figure for each core wind case, perfect forecast, all three controllers.
  - `lambda.png`: λ over time per core case, with the table value dashed.
  - `eta_ref.png`: altitude per η_ref, one panel per case, plus a fair-energy panel.
  - `horizon.png`: fair energy and worst solve time against N, per case.
  - `goal.png`: altitude for goal ±30 in the headwind, tailwind, rising and sinking cases.
  - `forecast_error.png`: saving against error size, one panel per case and kind, one line per baseline.
  - `forecast_error_failures.png`: failures by tolerance.
  - `stability.png`: V and z over time.
  - `why_<n>.png`: copied from Task 4.

  The style follows `analysis/plots.py`.

- [ ] **Step 1:** Write the smoke test and run it; expect FAIL.
- [ ] **Step 2:** Implement. Run the test and expect PASS. Run the module and check that every listed file exists.
- [ ] **Step 3: Commit** the script, the test, the figures and `summary.csv`, with `git commit -m "Uniform-wind report figures"`.

### Task 6: The two PDFs

**Files:**
- Create: `reports/uniform_wind/report.tex`, `reports/uniform_wind/summary.tex`, `reports/uniform_wind/build.md` (how to build), `reports/uniform_wind/report.pdf`, `reports/uniform_wind/summary.pdf`

**Interfaces:**
- Consumes: the Task 5 figures, `summary.csv`, the q-tables and savings CSVs, `why/summary.md`, and Yuki's documents as the template: `C:\Users\leema\.claude\uploads\fef7f972-9097-4450-91f1-0db97e06bf22\deb74342-report.pdf` (report) and `C:\Users\leema\.claude\uploads\fef7f972-9097-4450-91f1-0db97e06bf22\c835eb98-MPC Project Yuki.K Summary.pdf` (summary).

The structure mirrors Yuki's.

**`report.tex`** (article class, about 10-14 pages):
- Title "Steady wind: what the energy MPC does in uniform horizontal and vertical wind, and why", by Eric Lee, with the date and the code commit.
- **Summary:** 5-6 bold-lead bullets.
- **1 Setup and headline numbers:** one table per core wind case in Yuki's Table 1 format, with the three controllers as columns, plus the extra cases in one compact table.
- **2 The odd behaviours:** one subsection per Task 4 item. Each gives the observation, the cause and the test, with a figure.
- **3 The open questions for steady wind:** 3.1-3.7, each with a direct answer, a table and a figure.
- **4 For the team:** option B (measured-energy λ, needs agreement); the η_ref finding; how this relates to Yuki's still-air findings (the end-of-window dive, the pre-goal slow-down, the corner in d), stated only where the numbers support it.
- **5 Files and how to reproduce:** the exact commands.
- **Appendix:** the standard run plots.

**`summary.tex`:** a few pages mirroring Yuki's 3-page summary.
- Per core wind case: the standard run plot and a short dark box with the result (energy vs each baseline, notable behaviour).
- An "Open questions, steady wind" box: a table with one row per question and the answer in 1-3 sentences.

**Writing rules:**
- Every number comes from a CSV or a script output. Where a table is not printed by a script, the appendix gives the snippet that prints it.
- Plain technical English for teammates.
- Savings are given against each baseline, and failures are given with every saving.

**Build:**
- Install a LaTeX tool if none is on the PATH. Prefer `winget install --id TectonicTypesetting.Tectonic -e`; otherwise MiKTeX.
- `build.md` records the exact command.
- If no LaTeX tool can be installed, write the same content as HTML and print it to PDF with headless Edge (`msedge --headless --print-to-pdf`). Record that in `build.md`.

- [ ] **Step 1:** Write both `.tex` files.
- [ ] **Step 2:** Build them. Expected: both PDFs build with no errors and no `??` references. Render page 1 of each to PNG and look at it.
- [ ] **Step 3:** Cross-check 10 numbers in the PDFs against their CSV source. List them, with their sources, in your report.
- [ ] **Step 4: Commit** with `git commit -m "Uniform-wind summary and report PDFs"`.

### Task 7: Findings doc, README and PR text

**Files:**
- Modify: `docs/open_questions_uniform_wind.md`. Update every number to the Task 3 results, add the vertical cases, and point to the PDFs at the top.
- Modify: `README.md` (one line under Layout: `reports/uniform_wind/`)
- Create: `reports/uniform_wind/pr_body.md`, the PR description for the controller session: what is in the branch, a results table and the before-merging notes.

- [ ] **Step 1:** Update the doc and run its appendix snippets. Expected: each prints the values the doc states.
- [ ] **Step 2:** Run the full suite with `python -m pytest -q`. Expected: all pass.
- [ ] **Step 3: Commit** with `git commit -m "Findings doc and README for the uniform-wind report"`.
