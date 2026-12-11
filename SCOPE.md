# Project scope: energy-aware MPC for a small fixed-wing plane in wind

> **Original project plan (early December 2026), kept for reference.** The test cases and roles changed as the project went on, and the final comparison is the line-following MPC against the energy MPC. The current controllers, results and math are in [docs/model_and_mpc.md](docs/model_and_mpc.md) and the report [reports/final_report_draft.pdf](reports/final_report_draft.pdf).

ME C231A / EE C220B final project. What we are doing, how we test it, and who does what.
The math lives in [docs/model_and_mpc.md](docs/model_and_mpc.md); this page does not repeat it.

## 1. Question

Can an MPC that minimizes battery energy fly a small electric plane to a goal point through wind
using less energy than a well-tuned tracking MPC that holds altitude and flies the best speed for the
forecast wind, even when the forecast is wrong?

## 2. What is in and out

| In scope | Out of scope |
|---|---|
| 2D flight in the vertical plane (forward distance and altitude) | Turning, 3D flight |
| Point-mass model of the Skywalker X8 (published parameters); the simulated plane adds actuator lag as a stand-in for pitch dynamics | Full pitch dynamics, 6-DOF model, PX4, hardware |
| Wind forecast given to the controller; actual wind = forecast scaled by a drifting error, plus a drifting added error, neither known to it | Exploiting dynamic soaring |
| Two nonlinear MPCs in Python (CasADi + IPOPT) | Linear/robust MPC, learning-based MPC |
| Flying to a chosen goal point (distance and altitude) | Real-time guarantees on embedded hardware |
| Stretch: a wind estimator that predicts the wind from measurements, without the wind field | |

## 3. Plan in one paragraph

Model the X8 as a point mass with throttle and angle of attack as inputs (4 states: position,
altitude, airspeed, flight-path angle). Build three NMPCs with the same model, limits and smoothing:
two **baselines** that hold the goal altitude, one flying the still-air best-range speed whatever the
wind (a simple autopilot) and one flying the best-range speed for the wind it measured over the last
5 s (what a good pilot would do), and an **energy-aware** MPC whose cost is battery energy used, minus
credit for height and speed gained, plus a price per meter still to go to the goal. Tune all with the
same effort; the baselines must not be sacrificial opponents. The energy MPC plans with a wind
forecast and the baselines use no forecast; the simulated
plane flies through a wind that differs from it by slowly drifting errors (the forecast wind too strong
or too weak, plus wind it missed), and its throttle and angle of attack respond with a short lag the
MPCs do not model. Re-planning every step corrects for both. Fly both through the same wind cases and
compare fair energy (battery energy corrected for height and speed gained), time and limits.
Details and numbers: [docs/model_and_mpc.md](docs/model_and_mpc.md).

## 4. Test cases

Route: start at the goal altitude and cruise speed; goal point about 1-2 km ahead (TBD), same for
every case. Cases 1-6 first use a perfect forecast (no error), then repeat with forecast error.

1. **Still air.** Sanity check: the energy MPC should settle near the best-range speed,
   12.4 m/s (5.1 J/m), from [`tools/x8_trim.py`](tools/x8_trim.py).
2. **Steady headwind.** The energy MPC and the wind-optimized baseline should fly faster; expect little
   difference between them, and the zero-wind-optimized baseline to use more energy.
3. **Steady tailwind.** The energy MPC and the wind-optimized baseline should fly slower; expect little
   difference between them.
4. **Rising-air zone** (a smooth bump in vertical wind). Expect less throttle and some climbing
   (the energy MPC keeps more of the height).
5. **Sinking-air zone.** Expect both to cross quickly.
6. **Goal at a different altitude.** Checks that both controllers reach the goal point, not just
   the right distance.
7. **Forecast error sweep.** Repeat the wind cases with increasing error sizes (scale error and added
   error, separately and together, and a few correlation times $\tau$), several random seeds each. This gives the headline plot: energy saved
   versus forecast error.

## 5. What we measure

- **Fair energy** to reach the goal (J): battery energy minus (stored energy gained) / $\eta_{ref}$,
  so a controller cannot look better by arriving lower or slower; also raw battery energy and J/m
- Flight time (s), so saving energy by flying slowly shows up as a trade-off
- Whether each controller reaches the goal region and stays within all limits
- MPC solve time per step (mean and worst case)
- Fair energy saved by the energy MPC over each baseline, versus forecast error size
- Time below $V_{min}$, final altitude error, throttle travel (watching for odd behavior the cost
  invites, such as riding the speed limit or arriving at the edge of the goal region)
- Plots over distance: altitude, airspeed, throttle, angle of attack, for each controller and case

## 6. Stretch goal: wind estimator

Give the energy MPC no knowledge of the wind field. Measure the wind as the ground velocity minus the
air velocity, filter out the noise (for example with a Kalman filter), track how the wind is changing,
and predict it over the horizon. This is the course's disturbance-estimation idea. Compare three
versions of the energy MPC: true wind (best possible), estimated wind, and no wind. Further
improvements (terrain-aware wind, two layers, a 6-DOF model) are listed in
[docs/model_and_mpc.md](docs/model_and_mpc.md#10-possible-improvements-after-the-current-design-is-tested).

## 7. Milestones

| Date | Milestone |
|---|---|
| 11/22 | 1-page overview submitted (done) |
| 12/3 | Simulator and wind cases working; baseline MPC flies case 1 |
| 12/7 | Energy MPC working on all cases; first comparison plots |
| 12/10 | Stretch goal done or dropped; results frozen |
| 12/15 | Report (3-5 pages), 5-minute video, peer evaluations |

## 8. Roles (to fill in)

| Area | Owner |
|---|---|
| Simulator, wind forecast and forecast error | |
| Baseline MPC | |
| Energy MPC | |
| Wind estimator (stretch) | |
| Comparisons, plots, metrics | |
| Report and video | |

## 9. Prior work to cite

- Gryte et al. 2018; Reinhardt, Gryte and Johansen 2022; Coates et al. 2019: Skywalker X8 model
- Stastny and Siegwart 2018: NMPC guidance for fixed-wing UAVs
- Hirst, Reale and Frew 2025: path-following NMPC for small fixed-wing UAS
- Morando et al. 2026: wind-aware trajectory planning for gliding
- MacCready speed-to-fly theory
- Course notes (Borrelli, Bemporad, Morari) for MPC formulation
