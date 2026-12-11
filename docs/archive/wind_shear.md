# Wind shear: wind that grows with altitude (findings)

> **Earlier stage (12/7), kept for reference.** These findings use controllers that were later dropped (the whole-trip energy MPC and the wind-optimized baseline) and MPCs that predicted with the wind forecast. The current controllers, results and math are in [docs/model_and_mpc.md](../model_and_mpc.md) and the report [reports/final_report.pdf](../../reports/final_report.pdf).

Ian, 12/7. Branch `ian/wind-shear`.

Built on `dillon/custom` (PR #5, 24d953c) because it reuses Dillon's trip optimum and `ScheduledEnergyMPC`. No file in `flightlab/` was changed. Every number
comes from `reports/archive/wind_shear/summary.csv` (228 closed-loop flights and 6 trip optima); the full
tables are in [`reports/archive/wind_shear/tables.md`](../../reports/archive/wind_shear/tables.md).

## TL;DR

**The question.** In the other cases the wind does not depend on altitude, so the best altitude is
the one you start at. In a boundary layer the wind grows with height. A plane can then save energy by
changing altitude: going low into a weaker headwind, or high into a stronger tailwind. Does the
energy MPC find that, and how much is it worth?

**What I found.**

1. **The altitude choice is worth a lot in a headwind and little in a tailwind.** The trip optimum
   (least energy possible) dives to 30-75 m in a headwind shear and saves 1.6%, 8.9% and 19.8%
   against the measured-wind baseline (WO) at 2, 4 and 6 m/s. In a tailwind shear it climbs only
   about 10 m and saves 0.5-1.7%.
2. **The energy MPC goes the wrong way in every field.** It climbs into the stronger headwind (to 151 m
   at 4 m/s, 171 m at 6 m/s) and sinks into the weaker tailwind. It loses to WO in all 6 fields (-0.6%
   to -36.7%). Setting `eta_ref` per flight or from the optimum still loses in every field.
3. **Why: the price per remaining meter, lambda, does not depend on altitude.** The 10 s window
   (about 125 m) is too short to feel the better wind at another altitude, and `lambda * d_N` charges
   every remaining meter the same, wherever the window ends. So the altitude is chosen only by the
   trade between battery and stored energy, which `eta_ref` sets. Climbing into a growing headwind even
   adds airspeed (the wind-gradient effect), so each plan banks about 390 J of "free" stored energy
   while paying for it later in the stronger headwind. The `eta_ref` sweep shows it directly: 0.55 makes
   it dive (+7.6% in the headwind) but ruins the tailwind (-17.2%). `eta_ref` is the wrong knob here.
4. **A one-line fix works: make the price depend on the wind where the window ends.** The new
   terminal cost is `lambda * e*(w(z_N)) / e*(w(z_0)) * d_N`, where `e*` is the best-speed energy per
   meter from the speed-to-fly table the WO baseline already uses. With it, the energy MPC goes the
   right way in all 6 fields and beats WO in 4 of 6: **+16.4% in the 6 m/s headwind (optimum +19.8%)**,
   +3.1% at 4 m/s, +0.6 and +1.2% in the 4 and 6 m/s tailwinds; -0.1% and -0.4% in the 2 m/s fields.
   In a uniform wind the ratio is 1, so it is the current controller unchanged.
5. **It over-steers.** It dives to 30 m where the optimum stops at 44 m, and climbs to 124 m where
   the optimum stops at 112 m. Giving it a gradient forecast 50% too weak made it *better* (+7.8% in the
   4 m/s headwind). The price assumes the rest of the trip is flown at the window's end altitude, but
   the plane has to climb back to 100 m before the goal.
6. **With forecast errors it saves the most energy but is the least clean.** In the 4 m/s headwind
   at the default error size it averages +4.6% against WO (Eflight +0.3%, E045 -7.6%), but only 2 of 5
   flights are clean. Its steep first dive breaks the flight-path-angle limit for about a second, and
   in one seed it sinks under the 20 m altitude floor for 9 s.
7. **A wrong shear forecast is not dangerous.** A gradient forecast 50% too weak or too strong still
   gives +2.6 to +7.8% in the headwind and +0.8 to +0.9% in the tailwind. A forecast that misses the
   shear (one wind number for all altitudes) gives back exactly the current controller.

**What I am asking the team.**

- Should the cost-to-go depend on *where* the window ends, not just how far it is from the goal? This
  is the same lesson as Dillon's `eta_ref` result (one price per trip, a costate) one step further:
  lambda is a costate too, and in shear it depends on altitude. Is it worth adding as an option in
  `flightlab` (for rising and sinking air, `e*` would also need the vertical wind)?
- Add an altitude margin above `Z_MIN` (like `V_BACKOFF` for speed) before anything flies this low.
- For the video: the headwind-shear path figure is the clearest picture of "plan beyond the window"
  that we have.

![Paths](../../reports/archive/wind_shear/figures/paths.png)

*Figure 1. Altitude (top) and airspeed (bottom) with a perfect forecast, 4 m/s at 100 m. Right axis:
the wind speed at that altitude. Headwind (right): the optimum (dashed) dives into the weaker wind;
the energy MPC (orange) climbs into the stronger one; with the altitude-aware price (thick yellow) it
dives like the optimum, a little too far.*

## The wind

A linear boundary layer, zero at the ground: `w_x = s * g * z`, with `s = +1` for a tailwind and
`s = -1` for a headwind. The gradient `g` is 0.02, 0.04 or 0.06 1/s, giving 2, 4 or 6 m/s at the 100 m
cruise altitude and twice that at 200 m. No vertical wind. Names: `tail2`, `tail4`, `tail6`, `head2`,
`head4`, `head6`. Same route as every case: start in trim at 100 m and 12.35 m/s, goal 1500 m ahead
at 100 m.

Forecasts a controller can be given instead of the truth (the plane always flies the true field):
`uniform` (the 100 m wind at every altitude, so the shear is missed), `half` (gradient 50% too weak)
and `x1.5` (50% too strong).

## The controllers

| Short | Controller |
|---|---|
| ZW | `Baseline_zero_wind_optimized` (still-air best speed, holds altitude) |
| WO | `Baseline_wind_optimized` (best speed for the wind measured over the last 5 s, holds altitude); the main opponent |
| FO | `Baseline_forecast_wind_optimized` (best speed for the forecast wind along the plan, holds altitude) |
| E045 | energy MPC on `main`, `eta_ref` = 0.45 |
| Eflight | energy MPC, one `eta_ref` per flight from the forecast along the route (Dillon) |
| Eoracle | energy MPC with the trip optimum's median `eta_ref` (needs the true wind) |
| **Ealt** | **new: energy MPC with the altitude-aware price per remaining meter, `eta_ref` 0.45** |
| EaltF | Ealt with Eflight's `eta_ref` |
| optimum | Dillon's trip optimum (one open-loop least-energy solve with the true wind) |

Fair energy is priced at 0.45 for every flight, as in the other studies. A flight is clean if it
reaches the goal and breaks no limit (speed, altitude 20-300 m, goal cone) for more than 0.5 s.

## 1. Perfect forecast

*Table 1. Fair energy [J] and saving against WO. All flights clean. FO equals WO everywhere: both
hold 100 m, where the forecast and the measured wind agree.*

| Field | optimum | ZW | WO | E045 | Eflight | Eoracle | **Ealt** | EaltF |
|---|---|---|---|---|---|---|---|---|
| tail2 | 6456 (+0.5%) | 6504 (-0.2%) | 6491 | 6530 (-0.6%) | 6503 (-0.2%) | 6505 (-0.2%) | **6496 (-0.1%)** | 6557 (-1.0%) |
| tail4 | 5601 (+1.3%) | 5709 (-0.6%) | 5673 | 5774 (-1.8%) | 5694 (-0.4%) | 5698 (-0.5%) | **5636 (+0.6%)** | 5774 (-1.8%) |
| tail6 | 4940 (+1.7%) | 5087 (-1.2%) | 5027 | 5194 (-3.3%) | 5066 (-0.8%) | 5071 (-0.9%) | **4965 (+1.2%)** | 5058 (-0.6%) |
| head2 | 8836 (+1.6%) | 9018 (-0.4%) | 8984 | 9274 (-3.2%) | 9118 (-1.5%) | 9021 (-0.4%) | **9019 (-0.4%)** | 9058 (-0.8%) |
| head4 | 9954 (+8.9%) | 11179 (-2.3%) | 10931 | 12547 (-14.8%) | 11576 (-5.9%) | 11333 (-3.7%) | **10590 (+3.1%)** | 10611 (+2.9%) |
| head6 | 10915 (+19.8%) | 14699 (-7.9%) | 13618 | 18616 (-36.7%) | 15333 (-12.6%) | 20506 (-50.6%) | **11391 (+16.4%)** | 11416 (+16.2%) |

*Table 2. Where they fly: mean / lowest / highest altitude [m].*

| Field | optimum | E045 | Eflight | Ealt |
|---|---|---|---|---|
| tail4 | 108 / 100 / 112 | 93 / 86 / 101 | 97 / 93 / 101 | 119 / 100 / 124 |
| tail6 | 108 / 100 / 112 | 91 / 83 / 101 | 95 / 91 / 101 | 116 / 100 / 119 |
| head2 | 83 / 75 / 100 | 112 / 100 / 123 | 107 / 100 / 113 | 67 / 51 / 100 |
| head4 | 62 / 44 / 100 | 127 / 99 / 151 | 112 / 99 / 124 | 52 / 30 / 100 |
| head6 | 54 / 30 / 100 | 139 / 98 / 171 | 116 / 97 / 130 | 51 / 27 / 100 |

![Savings](../../reports/archive/wind_shear/figures/savings.png)

*Figure 2. Fair energy saved against WO, perfect forecast (FO is 0 everywhere).*

**Why the headwind matters more.** In a headwind the energy per meter rises steeply with the wind
(the ground speed shrinks), so getting out of it pays. In the 4 m/s field the optimum's mean altitude
is 62 m, where the headwind is 2.5 m/s instead of 4 (1.8 m/s at its lowest point, 44 m). In a tailwind the gain from more wind is
small, and the climb has to be paid back as height at the goal.

**Eoracle in head6 (-50.6%).** The optimum's median `eta_ref` there is 0.435, lower than 0.45, and a
lower `eta_ref` makes stored height worth more. So it climbs even higher (189 m). Same mechanism as
finding 3, not a bug.

## 2. Why the energy MPC goes the wrong way

The window cost is `E_used - E_credit + lambda * d_N` with `E_credit = (E_N - E_0) / eta_ref`.

- **lambda is the same for every remaining meter.** It is updated from the last plan's energy per
  meter (Dinkelbach), which was flown at the current altitude. Ending the window 20 m lower, where
  the whole rest of the trip would be cheaper, does not lower the price of the rest of the trip.
- **The window cannot see it either.** Diving 20 m in the 4 m/s headwind field lowers the headwind by
  0.8 m/s, which cuts the best-speed energy per meter from 7.37 to 6.81 J/m. Felt only for the last
  few seconds of a 10 s window, that is worth about 17 J. Over the remaining 1400 m it is about 790 J.
- **What is left is the stored-energy trade.** Whether to climb or dive is decided by `eta_ref`:
  below the marginal efficiency, stored height is cheap to buy, so it climbs; above it, height is
  worth spending, so it dives.
- **The shear adds a push the wrong way.** Climbing in a headwind that grows with height raises the
  airspeed (the wind-gradient effect, the same one dynamic soaring uses). The plan counts this as
  stored energy. In the 4 m/s headwind every E045 plan banks 380-414 J of credit against 1080-1120 J
  of battery. The cost, a stronger headwind for the rest of the trip, comes after the window. In a
  tailwind shear, diving raises the airspeed, so it sinks.

![eta_ref](../../reports/archive/wind_shear/figures/eta_ref.png)

*Figure 3. Fixed `eta_ref` sweep (orange). A high `eta_ref` makes it dive: right in the headwind,
wrong in the tailwind. The value matched to the wind (star, diamond) is in the bad region in the
headwind. The altitude-aware price (square) is at 0.45 and beats every fixed value in the tailwind.*

## 3. The fix: an altitude-aware price per remaining meter

`experiments/shear/altitude_price.py` (`AltitudePriceEnergyMPC`, a subclass of Dillon's
`ScheduledEnergyMPC`):

    terminal = kappa * e*(w_x(x_N, z_N)) * d_N
    e*(w)    = battery energy per ground meter at the best speed for wind w
               (flightlab.model.speed_to_fly.best_energy_per_meter, as a CasADi spline)
    kappa    = lambda / e*(w_x at the plane)          set before each solve

At the plane's own altitude the price is still lambda, and the Dinkelbach update is unchanged.
Ending the window where the wind is better lowers the price of the remaining distance in proportion.
Climbing back to the goal altitude is still charged by the stored-energy term. It costs about twice
the solve time of E045 (mean 28-42 ms, worst 0.27-0.39 s against the 0.5 s step) and about twice the
throttle travel.

**Weak points.**

- **It over-steers** (Table 2): 30 m instead of 44 m in head4, 124 m instead of 112 m in tail4. The
  price assumes the whole rest of the trip at the window's end altitude. A price averaged between the
  end altitude and the goal altitude is the obvious next try. The "half" forecast below behaves like
  that and does better.
- **The first seconds are violent in a headwind.** It dives from 100 to 70 m in 6 s and the airspeed
  peaks at 22.4 m/s (Figure 1), then it slows down. That is legal with a perfect forecast, but with
  forecast errors it breaks the flight-path-angle limit (section 4).
- **EaltF (per-flight `eta_ref`) is not better than Ealt.** In the tailwinds it climbs higher still
  (134 m in tail4) and loses. Once the price sees the wind, 0.45 works better.

## 4. Forecast errors

Drifting forecast errors (the `both` model from `experiments/run_case.py`) at 1x and 2x the default
size, 5 seeds, in tail4 and head4. Savings are paired against WO with the same seed.

*Table 3. Mean saving against WO (min to max) and clean flights out of 5.*

| Field | error | ZW | E045 | Eflight | Eoracle | **Ealt** | EaltF |
|---|---|---|---|---|---|---|---|
| tail4 | 1x | -1.1% (5) | -2.7% (5) | -1.3% (5) | -1.4% (5) | **-0.6% (5)** | -2.2% (5) |
| tail4 | 2x | -3.1% (5) | -6.1% (0) | -6.0% (1) | -6.1% (1) | **-5.1% (1)** | -7.8% (3) |
| head4 | 1x | -4.6% (5) | -7.6% (5) | +0.3% (5) | +1.9% (5) | **+4.6% (2)** | +4.5% (2) |
| head4 | 2x | -3.9% (5) | -1.5% (2) | +4.6% (2) | +5.7% (2) | **+6.4% (3)** | +6.5% (0) |

WO itself is clean in 5/5, 4/5, 5/5 and 2/5 of these. The spread is wide (Ealt in head4 at 1x: -3.3
to +9.5%).

![Errors](../../reports/archive/wind_shear/figures/errors.png)

*Figure 4. Each dot is one seed; hollow = not clean.*

Why the Ealt flights are not clean. In the headwind, the steep first dive breaks the flight-path-angle
limit for 0.7-1 s in most seeds. There are short dips under `V_min` (0.7-2 s). Seed 2 sinks under the
20 m floor (9 s at 1x, 16 s at 2x, lowest 18-19 m). Most flights also arrive 10-12 m low, at the
bottom edge of the goal cone. Next things to try: a gentler dive (a smaller flight-path-angle limit
in the plan), a planned altitude margin (like `V_BACKOFF`), and Dillon's 0.8 m/s speed margin.

## 5. A wrong forecast of the shear

*Table 4. Saving against the perfect-forecast WO, with the lowest and highest altitude [m]. All clean.*

| Field | forecast | FO | E045 | Eflight | **Ealt** |
|---|---|---|---|---|---|
| tail4 | true | +0.0% | -1.8% (86-101) | -0.4% (93-101) | **+0.6% (100-124)** |
| tail4 | uniform | +0.0% | -0.2% (95-101) | +0.5% (100-106) | **-0.2% (95-101)** |
| tail4 | half | -0.1% | -0.4% (93-100) | +0.0% (99-101) | **+0.8% (100-120)** |
| tail4 | x1.5 | -0.1% | -4.0% (81-101) | -1.5% (89-101) | **+0.9% (100-121)** |
| head4 | true | +0.0% | -14.8% (99-151) | -5.9% (99-124) | **+3.1% (30-100)** |
| head4 | uniform | +0.0% | -7.2% (99-126) | +0.1% (98-103) | **-7.2% (99-126)** |
| head4 | half | -0.7% | -9.3% (100-129) | -5.2% (100-116) | **+7.8% (45-100)** |
| head4 | x1.5 | -1.6% | -26.0% (98-161) | -8.6% (97-124) | **+2.6% (28-100)** |

- With `uniform` the price ratio is 1, so Ealt flies exactly like E045 (same numbers). That is a
  check that the new term does nothing when there is no shear.
- E045 gets worse the stronger the shear it is told about. The forecast feeds the wrong-way push of
  section 2.
- Ealt stays ahead of WO with the gradient 50% off either way. A shear forecast does not have to be
  exact; knowing that the wind is weaker lower down is most of the value.

## 6. The team's open questions, for wind shear

| Question | Answer in shear |
|---|---|
| Does the energy MPC beat the baselines? | Not as it is on `main` (loses in all 6 fields). With the altitude-aware price, yes in 4 of 6, by up to 16.4%. |
| Is `eta_ref` the main lever? | No. It is the only lever the current controller has for altitude, so it looks like one, but no fixed value works in both directions. |
| Does lambda need memory? | Not the issue here: lambda is steady (about 7.2 J/m in head4). It needs to depend on altitude. |
| How much forecast error can it handle? | Energy: at 1x, Ealt is the best controller in the headwind (+4.6%). Limits: its first dive and the 20 m floor need margins. |
| Is it fast enough? | Yes with a perfect forecast: worst solve 0.39 s (Ealt) against the 0.5 s step. EaltF's worst is 0.9 s. |

## 7. Not done

- The averaged price (between the window's end altitude and the goal altitude) suggested by the
  over-steer.
- An altitude margin above `Z_MIN`, and the 0.8 m/s speed margin, for Ealt.
- Ealt on the other cases (uniform: identical by construction; rising/sinking and custom: `e*` needs
  the vertical wind, `best_energy_per_meter(w_x, w_z)` already supports it).
- A longer horizon as the brute-force alternative to the new price.

## 8. How to rerun

    pip install -e .
    python -m pytest tests/test_shear.py                  # 10 checks, a few seconds
    python -m experiments.shear.study --workers 14        # 228 flights and 6 optima, about 10 min
    python -m experiments.shear.figures                   # figures and tables.md

Flights are cached in `results/shear/runs/` (not in git).

| File | What |
|---|---|
| `experiments/shear/fields.py` | the six shear fields and the wrong forecasts (`uniform`, `half`, `x1.5`) |
| `experiments/shear/altitude_price.py` | the altitude-aware price (`AltitudePriceEnergyMPC`) |
| `experiments/shear/study.py` | the flights, metrics and `summary.csv` (groups perfect, eta, errors, belief, altprice) |
| `experiments/shear/figures.py` | figures and `tables.md` |
| `tests/test_shear.py` | field values, gradient sign, the `e*` spline, one solve |
