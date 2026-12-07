## What this branch adds

Tests of the energy MPC in steady (uniform) wind, horizontal and vertical, against both baselines, with a report.

- **Vertical cases** in `flightlab/wind/cases.py`: `rising_uniform` and `sinking_uniform` (option `wz`). Additive only; the defaults of the existing cases are unchanged.
- **`experiments/open_questions/`**: one script per open question in `docs/model_and_mpc.md` (`q1_lambda.py` ... `q7_stability.py`), `why.py` for the causes of the odd behaviours, and `common.py`.
- **`analysis/uniform_wind_figures.py`**: figures, `summary.csv` (every metric of all 1477 flights) and the failure counts by breach tolerance.
- **Two PDFs** in `reports/uniform_wind/`: `report.pdf` (full) and `summary.pdf` (short, 6 pages), with LaTeX sources, tables and `tables.py`. A shorter text version is `docs/open_questions_uniform_wind.md`.
- **`experiments/open_questions/eta_forecast.py`** (follow-up, report Section 4.1): η_ref set from the forecast wind, flown in all 9 cases with and without forecast error.
- **`experiments/open_questions/corner.py`** (follow-up, report Section 4.2) and a new opt-in `EnergyMPC` option `d_eps` (default 1 m, unchanged): rounds the corner in the distance term that slows the solver near the goal.
- Tests in `tests/test_open_questions.py` (new).

Cases: still air, headwind 6 m/s, tailwind 8 m/s, rising 0.5 m/s and sinking 0.5 m/s, plus headwind 3 m/s, tailwind 4 m/s, rising 1 m/s and sinking 1 m/s. Three controllers: `Baseline_zero_wind_optimized` (ZW), `Baseline_wind_optimized` (WO) and `energy`.

## Headline results

Perfect forecast, fair-energy saving of the energy MPC (positive means it used less). All of these flights are clean.

| Case | vs ZW | vs WO |
|---|---|---|
| still air | -0.18% | -0.17% |
| headwind 6 m/s | +6.07% | -1.40% |
| tailwind 8 m/s | +2.10% | +0.34% |
| rising 0.5 m/s | +2.82% | -10.29% |
| sinking 0.5 m/s | +2.99% | -0.62% |
| rising 1 m/s | not meaningful (uses 1661 J more) | not meaningful (uses 2519 J more) |

- Most of the gap to WO is η_ref: the plane holds height only where η_ref equals the marginal efficiency of the propulsion at the level-flight throttle (0.433 to 0.495 over these cases, not 0.45). With η_ref matched per case the result against WO is -0.14% (headwind), +1.77% (rising 0.5) and -0.28% (sinking 0.5).
- **Follow-up: η_ref set from the forecast** (one value per flight, no tuning). Against WO with a perfect forecast: rising 0.5 m/s -10.29% → +1.77%, rising 1 m/s 2519 J worse → 119 J better, headwinds and sinking air within 0.42%, tailwinds slightly worse. With forecast error the rising-air gain holds (-19.26% → +3.97%); clean flights unchanged (59 vs 58 of 79). It does not fix the tailwind failures, and in the headwind at twice the error it fails 4 of 5 (2 of 5 at 0.45).
- **Follow-up: rounding the corner in d** (`d_eps` = 10 m instead of 1 m). Median iterations near the goal from up to 64 to 17-18, worst near-goal solve 742 → 100 ms; no flight changes between clean and failed, fair energy +0.9 J on average.
- Forecast error mostly costs flights, not energy. Over 395 forecast-error flights per controller (breach longer than 0.5 s) the energy MPC fails 117, WO 67 and ZW 6. At a 2 s tolerance the energy MPC fails 3 and the baselines none.
- The 11 m goal miss is the geometry of the goal cone, not a controller error.

## For the team

1. **Option B (λ from measured energy) needs the team's agreement.** It would set λ from the fair energy per meter actually flown instead of from the plan. It is not implemented and was not tested; in steady wind the report expects a small gain (λ held at the table value changes the saving by at most 0.08 points).
2. **η_ref should match the marginal efficiency.** The default 0.45 is not the best value in any wind case, and the right value depends on the wind. This is the largest lever in steady wind. In strong lift η_ref must be at least the largest marginal efficiency at zero throttle (0.600) or the plan buys height it cannot use. Setting it from the forecast is tested in report Section 4.1 (above); deciding whether to make it the default, and how to extend it to wind that changes along the route (Landon's trip optimum), needs the team.
3. **Corner width `d_eps`.** 10 m removes the slow solves near the goal at no measurable cost (report Section 4.2). Making it the default changes the controller, so it needs Ian's agreement.
4. The tailwind best speed is 0.3 m/s above the planning limit, and under forecast error both wind-aware controllers dip below V_min. A larger margin and the 0.5 s breach tolerance are worth agreeing on; neither was tested.

## Before merging

- The branch is rebased on `main` (f84e7e6).
- `results/` is git-ignored. The numbers come from flights that are rebuilt with the commands in report Section 5 (about an hour and a half on 14 workers). The PDFs, figures, tables and `summary.csv` are committed, so reading them needs no rerun.
- Edits to existing files are additive; new options default to the old behaviour. The one edit to the controller is the `d_eps` option in `flightlab/mpc/energy.py` (default 1 m = today's behaviour).

🤖 Generated with [Claude Code](https://claude.com/claude-code)
