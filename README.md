# Energy-aware MPC for a small fixed-wing UAV in vertical wind

ME C231A / EE C220B final project (Fall 2026). Ian Doud, Dillon Alcouffe, Eric Lee, Landon Krivanec,
Yuki Kin.

A Skywalker X8 (3.4 kg flying wing, 2D point-mass model with pitch-rate input) flies to a goal through
rising and sinking air, shear and fronts. We compare two nonlinear MPCs (CasADi + IPOPT, 10 s horizon,
re-planned every 0.5 s):

- **Line MPC**: follows the straight line to the goal at the best still-air speed, ignoring the wind.
- **Energy MPC**: each step picks the airspeed and climb angle with the least battery energy per meter
  of ground, counting height gained from rising air, and stays near the goal altitude with a soft
  funnel and a goal cone.

Neither controller is given the wind field: both only measure the wind where the plane is. Some flights
add slowly drifting noise to the wind. In 13 wind cases the energy MPC saves 11–40% of the (fair)
battery energy when there is rising or sinking air to use and 2–7% in horizontal wind; on 69 unseen
test flights it saves 12.5% on average.

**Start here**

| What | Where |
|---|---|
| Report (PDF) | [reports/final_report_draft.pdf](reports/final_report_draft.pdf) (LaTeX source in [reports/latex/](reports/latex/)) |
| Model, controllers, every number | [docs/model_and_mpc.md](docs/model_and_mpc.md) |
| Flight videos and charts, 13 cases | [results/main_goal1_best_knobs/](results/main_goal1_best_knobs/) (`<case>_final.mp4`, `<case>_final_flight.png`) |
| Tuned knobs and test-set scores | [results/tuning/](results/tuning/) (`best_knobs.json`, `score_test_best.csv`) |

## Layout

    flightlab/            the package (pip install -e .)
      model/              X8 numbers (params.py), CasADi equations of motion (dynamics.py), trim,
                          best speed for a given wind (speed_to_fly.py)
      wind/               wind-field pieces (forecast.py), drifting noise (errors.py), test cases
      simulator.py        flies the plane through the true wind (field + noise)
      mpc/                shared MPC pieces (common.py) and the earlier baselines
    experiments/
      pitch_rate.py       5-state pitch-rate model, MPC base (predicts with the measured wind), simulator
      energy_rate.py      the energy MPC (PitchEnergyVGFunnel) and the line MPC (PitchLineZWArrive)
      main_pair.py        flies both controllers and the trip optimum on the 13 main cases
      tuning/             flight sets (cases.py) and Bayesian tuning with Optuna (tune.py)
      custom/, shear/     earlier studies (see "Earlier stages" below)
    analysis/             fair energy and metrics, plots, videos
    tests/                pytest checks
    tools/                X8 cruise numbers and step checks
    docs/                 the math and findings
    reports/              the final report and earlier study reports
    results/              flights, videos and tuning results

## Setup

    python -m venv .venv
    .venv\Scripts\activate        (Windows)   or   source .venv/bin/activate
    pip install -r requirements.txt
    pip install -e .
    python -m pytest

MP4 videos need ffmpeg (add `--gif` to make GIFs instead).

## Reproducing the results

    # the 13 main cases: line MPC, energy MPC and trip optimum, with videos
    C="still_air headwind tailwind rising_air sinking_air shear_head6 shear_tail6 custom_front custom_front_lift custom_front_late custom_street custom_wave mixed"
    GOAL_R=1 KNOBS=results/tuning/best_knobs.json python -m experiments.main_pair --eta final $C

    # tuning (49 flights) and the held-out test set (69 flights)
    python -m experiments.tuning.tune optimize --trials 160
    python -m experiments.tuning.tune score --set test --knobs best

`MAX_WORKERS` sets the number of worker processes (default 10). `PREDICT_WIND=forecast` makes the MPCs
predict with the wind field instead of the measured wind (the earlier setup). Details and the meaning
of every setting: [docs/model_and_mpc.md](docs/model_and_mpc.md).

## Earlier stages

Kept for reference; they use controllers that were later dropped and MPCs that predicted with the
wind forecast:

- [SCOPE.md](SCOPE.md): the original project plan.
- [docs/wind_shear.md](docs/wind_shear.md), [docs/custom_wind.md](docs/custom_wind.md) and their reports
  in [reports/wind_shear/](reports/wind_shear/) and [reports/custom/](reports/custom/): the per-wind
  studies of the earlier whole-trip energy MPC.
- [docs/energy_mpc.mm.md](docs/energy_mpc.mm.md), [docs/parked/](docs/parked/): that earlier design.
- `experiments/run_case.py`, `experiments/sweep.py`, `flightlab/mpc/`: the first controllers and
  test tools.
