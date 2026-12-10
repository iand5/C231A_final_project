# Open questions in uniform wind: findings

Eric Lee, 12/4. Branch `eric/uniform-wind-tests`. This note is the short version. The full text, with all
tables and figures, is **`reports/uniform_wind/report.pdf`**; a short (6-page) summary is
`reports/uniform_wind/summary.pdf`. Section numbers below point into the report. Every number here is
taken from the report, its tables (`reports/uniform_wind/tables/*.tex`) or `reports/uniform_wind/summary.csv`.

`docs/model_and_mpc.md` ("Open questions to test") lists seven things that could go wrong with the energy
MPC. This note answers each one in steady wind (uniform horizontal and vertical), with still air as the
reference.

## What was run

- **Cases.** Core: still air, headwind 6 m/s, tailwind 8 m/s, rising 0.5 m/s, sinking 0.5 m/s. Extra
  (perfect forecast, plus errors of kind "both" at size 1 in Q6): headwind 3 m/s, tailwind 4 m/s, rising
  1 m/s, sinking 1 m/s. The vertical cases (`rising_uniform`, `sinking_uniform`, the `wz` option) are new in
  `flightlab/wind/cases.py`. 1477 distinct flights in all.
- **Three controllers.** `Baseline_zero_wind_optimized` (ZW, always 12.35 m/s, on the straight line from
  start to goal: the version of branch `dillon/zero-wind-line`, flown again 12/9, so every ZW number here
  is from those flights), `Baseline_wind_optimized`
  (WO, best speed for the wind it measured over the last 5 s, no forecast) and `energy` (E, the energy MPC).
  Under forecast error WO sees the true wind and the energy MPC does not.
- **Fair energy** is battery energy minus the stored energy gained, priced at η_ref = 0.45 for every flight.
  A flight **fails** if it misses the goal, breaks a limit for more than 0.5 s, or errors.
  **Saving** = 100 (E_base − E_energy) / E_base, positive when the energy MPC used less. Every saving is
  given against *each* baseline, only over pairs where both flights are clean, together with the failure
  counts. Perfect-forecast and forecast-error flights are never pooled.
- **Forecast error.** Default σ_ε = 0.2, σ_e = 0.5/0.3 m/s, τ = 30 s, seeds 1-5. Q6 flies seeds 6-15 as well
  for every group with fewer than 4 clean pairs against either baseline (13 groups, 390 flights). A dagger
  (†) marks a mean that one or two seeds dominate. A double dagger (‡) marks a cell that leaves out of the %
  the clean pairs whose baseline fair energy is ≤ 0 (the % would flip sign); the joules are over all pairs.
  If more than a quarter of a cell's clean pairs are like that, the cell is **not meaningful** and gives only
  the joules (`NEG_BASE_MAX` in `reports/uniform_wind/tables.py`).
- Rising 1 m/s: both baselines have negative fair energy, so a percentage is **not meaningful**. The report
  gives the energy MPC's fair energy minus the baseline's instead.

Scripts: `experiments/open_questions/q1_lambda.py` ... `q7_stability.py`, plus `why.py` (the causes of
the odd behaviours). Figures and tables: `analysis/uniform_wind_figures.py`,
`reports/uniform_wind/tables.py`. To rebuild everything, see report Section 5. `results/` is git-ignored.

## Summary

Perfect forecast, fair-energy saving of the energy MPC (all 15 core flights clean):

| Case | vs ZW | vs WO |
|---|---|---|
| still air | −0.18% | −0.17% |
| headwind 6 m/s | +6.07% | −1.40% |
| tailwind 8 m/s | +2.10% | +0.34% |
| rising 0.5 m/s | +3.17% | −10.29% |
| sinking 0.5 m/s | +2.97% | −0.62% |
| rising 1 m/s | not meaningful (E uses 1517 J more) | not meaningful (E uses 2519 J more) |

| # | Question | Answer in steady wind |
|---|---|---|
| 1 | Does the λ update work? | Yes, within a few solves. In cruise it sits 1.8-7.5% below the speed-to-fly table. That costs at most 0.08 points. |
| 2 | Sensitivity to η_ref | Large. 0.45 is best of 0.35/0.45/0.6 in every case, but it is not the best value for any wind case. |
| 3 | Is 10 s enough? | Depends on the wind. N = 20 is best in still air and headwind; in rising air N = 40 is much better. |
| 4 | Reaches the goal? | Yes with a perfect forecast (30 of 30). With errors the energy MPC fails 5 of 30 flights (limits only). |
| 5 | Cost matches metric? | Not in steady wind: battery minus fair is −845 J (sinking) to +1416 J (rising). |
| 6 | How much forecast error? | The energy MPC fails 117 of 395 error flights (WO 67, ZW 1). Savings against ZW hold in headwind and sinking air. Against WO it mostly stays behind. |
| 7 | Stable? | Yes. No oscillation, with or without lag. |

## The odd behaviours (report Section 2)

**Climb in the headwind and rising air, sink in sinking air (2.1).** In cruise the energy MPC climbs 17.6 m
(headwind) and 25.3 m (rising), and sinks 15.3 m (sinking) and 7.7 m (tailwind). Cause: the plane holds
height only where η_ref equals the marginal efficiency of the propulsion at the level-flight throttle. At each
case's best speed that is 0.4708 (headwind), 0.4950 (rising), 0.4402 (sinking), 0.4334 (tailwind), not 0.45.
Test: rerun with η_ref set to that value. The drifts drop to +0.9, +3.4 and −2.4 m. Against WO the result
becomes −0.14% (headwind), +1.77% (rising) and −0.28% (sinking). A residual climb of 3-6 m remains in still
air, the tailwind and rising air; its cause is not known.

**λ below the table (2.2).** The plan's own energy per meter is 1.2-7.5% below the table in the 8 cases
where the table is above the λ floor. The flown fair energy per meter is within −0.3 to +1.9% of the table, so
the plan is optimistic, not the table. Every plan ends nose-down and faster; that is a correlation, not a
tested cause.

**Near V_min (2.3).** In the tailwind (56.3 s) and rising air (113.3 s) the plane is near V_min before
the window reaches the goal, because the best speed is at or near the planning limit V_min + 0.3. The
tailwind is a knife edge (best speed 0.3 m/s above the limit).

**Paid climb in rising air of 1 m/s (2.4).** The energy MPC spends 3364 J of battery to climb to the top of
the goal cone (44 J ZW, 10 J WO), because η > η_ref there. With η_ref = 0.6 the climb disappears and it ends
119 J better than WO.

**The 11 m goal miss (Q4).** Geometry, not an error: the run stops 20 m from the goal, and on the cone edge
that is about 16.3 m short and 11.6 m off in altitude. The headwind flight stops 16.2 m short, +11.6 m high.

## Q1. Does the λ update work? (report 3.1)

Yes. λ follows the plan's own energy per meter within a few solves; the minimum-progress constraint was
active in at most 0.5% of the solves of any of the 99 Q1 energy flights. Holding λ at the table value changes
the saving by at most 0.08 points (perfect forecast), and with scale errors the updating, table and oracle
values agree within 0.1 points. Holding it at the still-air 5.11 J/m gives savings of −8.86% (headwind) and −35.39%
(rising) against WO. Near the goal λ rises above the table (9.40 J/m at the end in the headwind).

| Case | Table λ | vs ZW, WO (updating) | vs WO, λ fixed at 5.11 |
|---|---|---|---|
| headwind | 9.16 | +6.07, −1.40 | −8.86 |
| tailwind | 3.04 | +2.10, +0.34 | −1.46 |
| rising 0.5 | 1.94 | +3.17, −10.29 | −35.39 |
| sinking 0.5 | 7.88 | +2.97, −0.62 | −4.38 |

With scale errors in the tailwind, WO fails 3 of 5 flights and the energy MPC 4 of 5, so there is at
most one clean pair (report Appendix B).

## Q2. How sensitive is it to η_ref? (report 3.2)

Very. 0.45 has the lowest fair energy in every case. At 0.35 the plane climbs to the cone top and 4 of 5
flights fail (+16.5 to +186% fair energy). At 0.6 it sinks to the bottom of the cone (+4.5 to +13.0%) and the
headwind flight fails. But 0.45 is not the right value for any wind case; the matched value lies between 0.433
and 0.495 (2.1). This is the largest lever in steady wind.

## Q3. Is a 10 s window long enough? (report 3.3)

It depends on the wind (savings vs ZW, vs WO):

| Case | N = 10 | N = 20 | N = 40 |
|---|---|---|---|
| still air | −1.40, −1.39 | −0.18, −0.17 | −0.39, −0.38 |
| headwind | +4.38, −3.22 | +6.07, −1.40 | +5.15, −2.40 |
| tailwind | +1.63, −0.14 | +2.10, +0.34 | +2.05, +0.29 |
| rising 0.5 | −8.46, −23.68 | +3.17, −10.29 | +7.68, −4.92 |
| sinking 0.5 | +3.57, +0.03 | +2.97, −0.62 | +1.95, −1.66 |

Solve times are with 14 flights in parallel, so they say little.

## Q4. Does it reach the goal reliably? (report 3.4)

With a perfect forecast, yes: all 30 flights with the goal 30 m above or below the start are clean. With
forecast errors (seeds 1-3) the baselines are clean in all 30 flights and the energy MPC fails 5 of 30, all
by limit breaches (1 headwind goal below, 1 tailwind goal above, 3 tailwind goal below). ZW follows the
straight line to the goal, and with a perfect forecast it then uses less fair energy than the energy MPC in
still air (E −0.67% goal above, −1.14% goal below) and in the tailwind with the goal above (−1.32%). The energy MPC
arrives about 11 m off the goal altitude; see the geometry above.

## Q5. Does the cost match the metric? (report 3.5)

Not in steady wind. Battery minus fair energy of the energy MPC is +836 J in the headwind and +1416 J in
rising air (it arrives high), and −701 J in the tailwind and −845 J in sinking air (it arrives low). After
the window passes the goal, the headwind and rising-air flights glide with the motor off (0 J); in the
tailwind and sinking air E spends about what WO spends (491 vs 498 J, 957 vs 953 J). Time near V_min over the whole flight is
large only in the tailwind (65.3 s; 56.3 s of it before the window reaches the goal, see 2.3) and rising
air (113.3 s).

## Q6. How much forecast error can it handle? (report 3.6)

Errors of kind "scale", "added" and "both", sizes 0.5, 1, 2, τ = 10, 30, 120 s.

- **Failures** (breach longer than 0.5 s; error flights of all nine cases, 395 each): ZW 1, WO 67, E 117.
  In the tailwind E fails 75 of 115 (WO 50, ZW 0), and all 15 seeds at scale ×2, both ×2 and τ = 10 s.
  At a 1 s tolerance: ZW 0, WO 14, E 42. At 2 s: 0, 0, 3. None missed the goal (report 3.6; `tables.py` prints the count).
- **Against ZW** the saving grows with error in the headwind (+6.07% perfect, +13.07% for "both" ×1,
  +15.48% ×2) and holds in sinking air (+2.14 to +3.10%). In the tailwind it holds with scale errors (+4.78%
  from only 4 pairs, because E failed 11 of 15) and shrinks with added errors (+0.84%, −0.06%; added ×2 is
  −11.14%†, 9 pairs, driven by seed 12 at −90%).
- **Against WO** the energy MPC mostly stays behind, as expected: WO measures the true wind. It is ahead in
  the headwind at larger sizes (+2.22% "both" ×1, +4.24% added ×2, +6.20% both ×2 from 3 pairs).
- **Negative baseline energy (‡).** A baseline can end with fair energy ≤ 0; a % saving is then meaningless,
  so those pairs are left out of the % and the cell is marked ‡ (the caption gives how many, and E's extra
  fair energy in joules over all clean pairs); over a quarter of the pairs, the cell is not meaningful. Every
  rising-air size-2 cell is a loss: −2061%†‡ and −338%† against ZW (single seeds with a baseline of 13 and 72 J), −8.81%†‡ against WO ("added", "both");
  "both" against WO (2 of 7 pairs negative) is not meaningful, +771 J. E uses 588 to 771 J more there. The tailwind added ×2 cell against WO is −13.14%†‡ (seed 12 left out).
- Rising 1 m/s with "both" errors: E uses on average 1190 J more than ZW (15 pairs) and 1670 J more than WO (11
  pairs; 5 and 5 of them have negative baseline energy, so both cells are not meaningful).

Per-cell tables (saving against ZW and against WO, with pair and failure counts): report Section 3.6 and Appendix B.

## Q7. Does it stay stable? (report 3.7)

Yes. Lag on and off give nearly the same flights (fair energy within 10 J). The energy MPC's second-half
airspeed spread (0.07-1.84 m/s) is the end of the flight, not an oscillation; the airspeed changes direction
once in every case except the headwind (3 times; the dip to 14.19 m/s comes just after the climb peak at
t = 130.6 s). Yuki's off-trim start test was not repeated.

## For the team (report Section 4)

1. **η_ref per wind.** Set η_ref to the marginal efficiency at the best speed
   (`flightlab.model.trim.eta_ref`) and the large drifts go; E is then within 0.3% of WO, or ahead of it in
   rising air. In strong lift η_ref must be at least the largest marginal efficiency at zero throttle (0.600),
   or the plan buys height it cannot use. Tested afterwards with η_ref set from the forecast: see below.
2. **Option B: λ from measured energy.** Set λ from the fair energy per meter actually flown. It needs the
   team's agreement and was not tested. Q1 suggests a small gain in steady wind (table λ changes the saving by
   at most 0.08 points).
3. **Tailwind margin.** The best speed in an 8 m/s tailwind is 0.3 m/s above the planning limit, and under
   forecast error E and WO dip below V_min (75 and 50 of 115 flights). This fits a too-small margin but was
   not tested. The 0.5 s breach tolerance matters too, see snippet B.
4. **Relation to Yuki's still-air findings.** The end-of-window dive shows in every case (correlation only).
   The pre-goal slow-down shows where the plane is near the goal altitude. Yuki's terminal-constraint option is
   not on `main` and was not tested; rounding the corner in d was tested afterwards (below).

## Follow-up: η_ref from the forecast (report Section 4.1, added 12/6)

Rule: once before the flight, from the forecast wind, η_ref = the marginal efficiency at the best speed and
the level-flight throttle there (clipped at 0 in strong lift). Values: 0.449 (still air), 0.471 / 0.459
(headwind 6 / 3), 0.433 / 0.440 (tailwind 8 / 4), 0.495 / 0.600 (rising 0.5 / 1), 0.440 / 0.438 (sinking 0.5 / 1).
Flown in all 9 cases, perfect forecast and errors ("both" ×1 and ×2, seeds 1-5; still air "added"), 79
settings; script `experiments/open_questions/eta_forecast.py`, table `tables/eta_forecast.tex`.

- **Perfect forecast, against WO:** rising 0.5 m/s −10.29% → +1.77%; rising 1 m/s 2519 J worse → 119 J better;
  headwinds and sinking air lose 0.14-0.42% instead of 0.62-1.40%; still air unchanged; both tailwinds slightly
  worse (+0.34 → −0.15%, +0.11 → −0.10%).
- **With errors:** the rising-air gain holds (−19.26% → +3.97% against WO at 0.5 m/s; 1610 J worse → 79 J
  better at 1 m/s). E beats WO in 30 of 56 clean pairs (25 of 54 at 0.45). Clean flights: 59 of 79 (58 at 0.45).
- **Not fixed:** the tailwind failures below V_min. In the headwind at twice the error E fails 4 of 5 flights
  (2 of 5 at 0.45); a possible reason, not tested, is that the 17 m drift-up at 0.45 is a height reserve.
- One value per flight only suits steady wind; Landon's trip optimum is the extension for a wind that changes
  along the route (both give 0.440 in sinking air).

## Follow-up: rounding the corner in d (report Section 4.2, added 12/6)

Once the window reaches past the goal, d is close to |z − z_G|, a V with its corner where the best plan ends, and
IPOPT needs many more iterations (Yuki). New opt-in `EnergyMPC` option `d_eps` (default 1 m, unchanged) sets how
far that corner is rounded. Flown with 1 m and 10 m side by side in all 9 cases, perfect forecast and "both" ×1
(seeds 1-5), 108 energy-MPC flights; script `experiments/open_questions/corner.py`, table `tables/corner.tex`.

- **Near the goal:** median iterations 64 → 17 (still air), 37-40 → 17-18 (headwind 6), 35-44 → 18 (headwind 3).
  Worst near-goal solve over all flights 742 → 100 ms; near-goal solves over the 500 ms step 2 → 0. Before the
  window reaches the goal both need 9 iterations. Rising air, tailwinds and sinking air: 13-18 iterations either way.
- **Cost:** none measurable. 47 of 54 clean either way, no flight changes status; fair energy +0.9 J on average
  (range −7 to +71 J); saving against WO moves by at most 0.18 points.
- Side effect: at x = x_G the distance reads 5 m instead of 0.5 m. Making 10 m the default needs Ian's agreement.

## Appendix: snippets

Run from the repo root (they use only `csv`). Output is what they printed on 12/4.

**A. Headline savings** (perfect forecast, from `reports/uniform_wind/summary.csv`).

```python
import csv
rs = list(csv.DictReader(open("reports/uniform_wind/summary.csv")))
clean = lambda r: r["reached goal"] == "True" and r["within limits"] == "True" and not r["error"]
zw, wo = "Baseline_zero_wind_optimized", "Baseline_wind_optimized"
fl = {}                      # perfect-forecast flights at the default settings, goal at the start altitude
for r in rs:
    if (r["forecast"] == "perfect" and r["lag"] == "True" and r["controller_kwargs"] == "{}"
            and "goal_dz" not in r["case_kwargs"]):
        fl[(r["case"], r["case_kwargs"], r["controller"])] = r
for (case, ck, c), e in fl.items():
    if c != "energy":
        continue
    out = []
    for b in (zw, wo):
        base = fl[(case, ck, b)]
        eb, ee = float(base["fair energy [J]"]), float(e["fair energy [J]"])
        if not (clean(e) and clean(base)):
            out.append("not clean")
        elif eb <= 0:
            out.append(f"not meaningful (energy MPC {ee - eb:+.0f} J)")
        else:
            out.append(f"{100 * (1 - ee / eb):+.2f}")
    print(f"{case} {ck}: saving vs ZW, WO:", " | ".join(out))
```

```
still_air {}: saving vs ZW, WO: -0.18 | -0.17
headwind {}: saving vs ZW, WO: +6.07 | -1.40
tailwind {}: saving vs ZW, WO: +2.10 | +0.34
rising_uniform {}: saving vs ZW, WO: +3.17 | -10.29
sinking_uniform {}: saving vs ZW, WO: +2.97 | -0.62
headwind_light {}: saving vs ZW, WO: +0.28 | -0.76
tailwind_light {}: saving vs ZW, WO: +0.74 | +0.11
rising_uniform {'wz': 1.0}: saving vs ZW, WO: not meaningful (energy MPC +1517 J) | not meaningful (energy MPC +2519 J)
sinking_uniform {'wz': 1.0}: saving vs ZW, WO: +8.56 | -0.90
```

**B. Q6 failures at three breach tolerances** (forecast-error flights, all nine cases).

```python
import csv
from collections import Counter
names = {"Baseline_zero_wind_optimized": "ZW", "Baseline_wind_optimized": "WO", "energy": "E"}
fails, flights = Counter(), Counter()
for r in csv.DictReader(open("reports/uniform_wind/failures_by_tolerance.csv")):
    fails[names[r["controller"]], r["tolerance [s]"]] += int(r["failures"])
    if r["tolerance [s]"] == "0.5":
        flights[names[r["controller"]]] += int(r["flights"])
for tol in ("0.5", "1.0", "2.0"):
    print(f"breach tolerance {tol} s:", {c: f"{fails[c, tol]} of {flights[c]}" for c in names.values()})
```

```
breach tolerance 0.5 s: {'ZW': '1 of 395', 'WO': '67 of 395', 'E': '117 of 395'}
breach tolerance 1.0 s: {'ZW': '0 of 395', 'WO': '14 of 395', 'E': '42 of 395'}
breach tolerance 2.0 s: {'ZW': '0 of 395', 'WO': '0 of 395', 'E': '3 of 395'}
```

**C. λ in cruise against the table** (`results/open_questions/why/lambda.csv`; `results/` is git-ignored,
so run `python -m experiments.open_questions.why` first, or read `reports/uniform_wind/tables/why_lambda.tex`).

```python
import csv
for r in csv.DictReader(open("results/open_questions/why/lambda.csv")):
    if r["source"] != "this run":
        continue
    print(f"{r['case']:16s} table {float(r['table [J/m]']):5.2f}  plan {float(r['plan e/m [J/m]']):5.2f} "
          f"({float(r['plan vs table [%]']):+.1f}%)  flown {float(r['flown fair e/m in cruise [J/m]']):5.2f}")
```

```
still air        table  5.11  plan  4.96 (-2.9%)  flown  5.11
headwind 6 m/s   table  9.16  plan  8.85 (-3.4%)  flown  9.26
tailwind 8 m/s   table  3.04  plan  2.96 (-2.6%)  flown  3.03
rising 0.5 m/s   table  1.94  plan  1.80 (-7.5%)  flown  1.98
sinking 0.5 m/s  table  7.88  plan  7.74 (-1.8%)  flown  7.90
headwind 3 m/s   table  6.67  plan  6.46 (-3.1%)  flown  6.68
tailwind 4 m/s   table  3.83  plan  3.73 (-2.7%)  flown  3.83
rising 1 m/s     table  1.00  plan -1.55 (-254.9%)  flown  0.36
sinking 1 m/s    table 10.35  plan 10.22 (-1.2%)  flown 10.42
```

**D. The η_ref test** (`results/open_questions/why/eta.csv`; git-ignored like C: run
`python -m experiments.open_questions.why` first, or read `reports/uniform_wind/tables/why_eta.tex`).

```python
import csv
for r in csv.DictReader(open("results/open_questions/why/eta.csv")):
    print(f"{r['case']:16s} matched eta_ref {float(r['eta at best speed [-]']):.4f}  drift {float(r['drift before end (eta 0.45) [m]']):+5.1f} -> "
          f"{float(r['drift before end (eta matched) [m]']):+5.1f} m  fair {float(r['fair energy (eta 0.45) [J]']):.0f} -> "
          f"{float(r['fair energy (eta matched) [J]']):.0f} J  (WO {float(r['fair energy (Baseline_wind_optimized) [J]']):.0f} J)")
```

```
still_air        matched eta_ref 0.4489  drift  +3.0 ->  +4.5 m  fair 7571 -> 7574 J  (WO 7559 J)
headwind         matched eta_ref 0.4708  drift +17.6 ->  +0.9 m  fair 13806 -> 13635 J  (WO 13616 J)
tailwind         matched eta_ref 0.4334  drift  -7.7 ->  +5.9 m  fair 4491 -> 4513 J  (WO 4506 J)
rising_uniform   matched eta_ref 0.4950  drift +25.3 ->  +3.4 m  fair 3287 -> 2928 J  (WO 2980 J)
sinking_uniform  matched eta_ref 0.4402  drift -15.3 ->  -2.4 m  fair 11779 -> 11740 J  (WO 11707 J)
```
