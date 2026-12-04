# Design: uniform-wind report (horizontal + vertical), rerun on `main`

Date: 2026-12-03. Owner: Eric Lee. Branch: `eric/uniform-wind-tests`, rebased onto `main` (f84e7e6).
Builds on `2026-12-02-open-questions-uniform-wind-design.md` (the first pass, run on the old
single-baseline code).

## Intent

Share Eric's uniform-wind results with the team in the same form as Yuki's still-air documents
("MPC Project Yuki.K Summary.pdf", 3 pages; "report.pdf", 10 pages). The numbers must come from the
code on `main` (package `flightlab`, two standard baselines), so they can be read next to Yuki's.
Audience: the teammates (Ian, Yuki and the others), who know the project.

Eric decided (2026-12-03): rebase and rerun everything; include steady vertical wind now; include a
"why" section like Yuki's Section 2.

## What changed on `main` that matters

- Package renamed `energy_mpc` → `flightlab` (rebase done, no conflicts; core tests pass).
- Two standard baselines: `Baseline_zero_wind_optimized` (always 12.35 m/s) and
  `Baseline_wind_optimized` (best speed for the wind **measured** over the last 5 s; no forecast).
  The old forecast-based baseline is gone from the default runs. Consequence: under forecast error the
  wind-optimized baseline sees the true wind and the energy MPC does not, so Q6 is expected to look
  worse for the energy MPC than in the first pass.
- New cases `headwind_light` (3 m/s) and `tailwind_light` (4 m/s).

## Goals

- Rerun the 7 open questions with all three controllers on `main`'s code, for horizontal and
  vertical steady wind.
- A "why" section explaining the 2-4 oddest behaviours in these cases, each backed by a test.
- Two PDFs mirroring Yuki's: a short summary and a full report. Built from committed sources by one
  command, with every number traceable to a table or script.
- PR #3 retargeted to `main` and updated.

## Non-goals

- Changing the controllers. Yuki's two proposed options (`d_round`, `terminal="steady"`) are not on
  GitHub; test `main` as it is. Option B (measured-energy λ) stays a proposal for the team.
- Rising/sinking *bumps*, goal-altitude and mixed cases (teammates' cases).

## Anti-goals

- Numbers in the documents that can't be regenerated from committed code.
- Claiming a saving from a flight that failed (goal missed or limit broken).
- Edits to Ian's files beyond small additive ones (new case functions, options with old defaults).

## Cases (builder's call, Eric may correct)

From `speed_to_fly` (holding altitude): rising 0.5 m/s → 10.6 m/s, 1.9 J/m; sinking 0.5 m/s →
14.4 m/s, 7.9 J/m; rising 1 m/s → 0 J/m (the plane holds height with the motor off, so stronger lift
gives the same answer).

| Group | Cases | Used in |
|---|---|---|
| Core | still air (reference), headwind 6, tailwind 8, **rising 0.5, sinking 0.5** | all 7 questions |
| Extra | headwind_light 3, tailwind_light 4, **rising 1.0, sinking 1.0** | perfect forecast + default errors (kind "both", scale 1, seeds 1-5): Q1 λ, Q5, Q6 summary row |

Vertical cases are new functions in `flightlab/wind/cases.py`: `rising_uniform(wz=0.5)` and
`sinking_uniform(wz=0.5)` using `Uniform(wz=...)`, optional `goal_dz` like the others.

## Comparison rules

- Savings are reported against **each** baseline separately (as Yuki's Table 5).
- Failure rule as before: a flight fails if it misses the goal or is not within limits (0.5 s
  tolerance; tolerance table at 0.5/1/2 s in Q6). Failures are counted per controller, savings only
  over pairs where both flights are clean. Perfect-forecast and error flights never pooled.

## The "why" section (builder picks the final 2-4 after the runs)

Candidates, each needs a test, not just a story:
1. **Headwind climb (41 m at η_ref 0.45).** Hypothesis: the true marginal efficiency at 14.8 m/s is
   not 0.45 (Yuki: 0.4495 at cruise, 0.428 at 10.9 m/s). Test: compute it with the trim tools, rerun
   with η_ref set to that value, see if the climb goes.
2. **λ about 3% low** (8.85 vs 9.16 J/m in the headwind). Hypothesis: Yuki's end-of-window dive, not
   wind. Test: plan energy per meter vs steady-flight table; λ fixed at table value.
3. **Tailwind near V_min for most of the flight.** Hypothesis: best speed 11.2 m/s sits near the
   planning limit V_min + 0.3, and/or the pre-goal slow-down starts early because the window covers
   more ground. Test: time the onset against "window end passes the goal".
4. A vertical-wind oddity, picked from the runs (e.g. what it does with free lift at 1 m/s).

## Documents

| Document | Mirrors | Content |
|---|---|---|
| `reports/uniform_wind/summary.pdf` | Yuki's summary | per core case: the standard run plot (`run_case <case> --plot`) and a short result box; then one open-questions table (rows = questions, columns = horizontal / vertical) |
| `reports/uniform_wind/report.pdf` | Yuki's report | Summary bullets; 1 Setup and headline numbers (table per core case, 3 controllers); 2 The odd behaviours (why section); 3 Open questions 3.1-3.7 with tables and figures; 4 Suggested changes / for the team (option B, η_ref, etc.); 5 Files and how to reproduce; appendix with standard plots |

- LaTeX sources + figures in `reports/uniform_wind/`, PDFs committed (they are for sharing). Built with
  a LaTeX tool installed for the purpose (tectonic or MiKTeX, builder's call); fallback HTML → PDF.
- Figures by `analysis/uniform_wind_figures.py` from the result tables and logs, matching
  `analysis/plots.py` style.
- `docs/open_questions_uniform_wind.md` updated to the new numbers (it stays the in-repo text).

## Run budget

Roughly 1000 flights with three controllers (Q6 is most of it), about 2.5-3 h on 12 workers. Old
cached runs are not reused (`--fresh`): controller names and code changed.

## Left to the builder

Figure layout, exact LaTeX tool, the final pick of why-items, how the scripts are extended for three
controllers (one controller list in `common.py`), and trimming seeds if the budget overruns (say so
in the report if done).

## Follow-ups

- Option B (measured-energy λ) — needs the team's agreement.
- Yuki's `d_round` / `terminal="steady"` options, once on `main`, could be rerun on these cases.
