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
add slowly drifting noise to the wind. In 13 wind cases the energy MPC uses 11–40% less battery
when there is rising or sinking air to use and 3–6% less in horizontal wind; on 69 test flights not used
for tuning it uses 12% less on average.

**Start here**

| What | Where |
|---|---|
| Presentation video (YouTube) | [youtu.be/feZ7Xd5SMFY](https://youtu.be/feZ7Xd5SMFY) |
| Report (PDF) | [reports/final_report.pdf](reports/final_report.pdf) (LaTeX source in [reports/final_report_source/](reports/final_report_source/)) |
| Slides (PDF) | [reports/final_presentation.pdf](reports/final_presentation.pdf) |
| Model, controllers, every number | [docs/model_and_mpc.md](docs/model_and_mpc.md) |
| Flight videos and charts, 13 cases | [results/final_cases/](results/final_cases/) (`<case>_final.mp4`, `<case>_final_flight.png`) |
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
    analysis/             fair energy and metrics, plots, videos; report/ makes the report's figures
    tests/                pytest checks
    tools/                X8 cruise numbers and step checks
    docs/                 the math (model_and_mpc.md); archive/ holds earlier stages
    reports/              the final report (PDF and LaTeX source) and slides; archive/ holds earlier study reports
    results/              final_cases/ (videos and charts), tuning/; archive/ holds earlier runs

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
    OUT_DIR=results/final_cases GOAL_R=1 KNOBS=results/tuning/best_knobs.json python -m experiments.main_pair --eta final $C

    # tuning (49 flights) and the held-out test set (69 flights)
    python -m experiments.tuning.tune optimize --trials 160
    python -m experiments.tuning.tune score --set test --knobs best

    # the report's extra flights (eta, worst flight, smoothing) and its six figures; needs the 13 main cases above
    python -m analysis.report.flights
    python -m analysis.report.figures

`MAX_WORKERS` sets the number of worker processes (default 10). `PREDICT_WIND=forecast` makes the MPCs
predict with the wind field instead of the measured wind (the earlier setup). Details and the meaning
of every setting: [docs/model_and_mpc.md](docs/model_and_mpc.md).

## Earlier stages

Kept for reference; they use controllers that were later dropped and MPCs that predicted with the
wind forecast:

- [docs/archive/](docs/archive/): the original project plan (`SCOPE.md`), the wind-shear and
  custom-wind findings of the earlier whole-trip energy MPC, and that earlier design.
- [reports/archive/](reports/archive/): the wind-shear and custom-wind study reports.
- [results/archive/](results/archive/): the 13 main cases flown with the earlier forecast-based
  prediction.
- `experiments/run_case.py`, `experiments/sweep.py`, `flightlab/mpc/`: the first controllers and
  test tools.
