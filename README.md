# Energy-aware MPC for a small fixed-wing plane in wind

ME C231A / EE C220B final project (Fall 2026).

We compare a well-tuned tracking MPC (it flies the best speed for the forecast wind) with an MPC that
minimizes battery energy, for a 2D point-mass model of the Skywalker X8 flying to a goal point through
wind whose forecast is wrong.

- **The math** (model, wind, energy, MPC problems, numbers): [docs/model_and_mpc.md](docs/model_and_mpc.md).
  This is the single source for the math; edit it directly.
- **The plan** (test cases, measurements, milestones, roles): [SCOPE.md](SCOPE.md).

## Layout

    flightlab/             the package (pip install -e .)
      model/               X8 numbers (params.py), CasADi equations of motion (dynamics.py), trim.py,
                           best speed for a given wind (speed_to_fly.py, for the wind-optimized baseline)
      wind/                forecast pieces (forecast.py), drifting errors (errors.py),
                           test cases (cases.py), field check and plots (check.py)
      simulator.py         flies the plane through the true wind (forecast + errors), with actuator lag
      mpc/                 common.py (shared NLP, limits, smoothing), baseline.py (zero-wind-optimized and
                           wind-optimized baselines), energy.py
      estimator.py         wind estimator, stretch goal (to come)
    experiments/           run_case.py (one case: fly, metrics, plot, animation), sweep.py (case 7)
      open_questions/      one script per open question in uniform wind (q1_lambda.py ... q7_stability.py);
                           findings in docs/open_questions_uniform_wind.md
    analysis/              metrics.py (fair energy etc.), plots.py (one flight, the sweep),
                           animate.py (gif / mp4 of a flight)
    tests/                 pytest checks of model, wind, simulator and controllers
    tools/                 x8_trim.py (cruise numbers), x8_modes.py (RK4 step check)
    reports/uniform_wind/  report.pdf and summary.pdf (steady-wind study: LaTeX sources, tables, figures, summary.csv)
    results/               saved runs and plots (not in git)
    docs/  report/

How the pieces connect: the simulator flies the plane through the forecast **plus** the errors, and
its throttle and angle of attack lag behind the commands; the MPCs only see the forecast (or, for the
stretch goal, the estimator's prediction) and a model without lag. The model and wind are written once
in CasADi, so the simulator and the MPCs use the same equations.

## Setup

    python -m venv .venv
    .venv\Scripts\activate        (Windows)   or   source .venv/bin/activate
    pip install -r requirements.txt
    pip install -e .

Check everything works:

    python -m pytest                       # model, wind, simulator and controller tests
    python tools/x8_trim.py                # cruise numbers in the docs
    python -m flightlab.wind.check        # wind cases: sizes, warnings, plots in results/wind/

## Running experiments

    python -m experiments.run_case rising_air                 # both controllers, perfect forecast
    python -m experiments.run_case rising_air --seed 1 --plot --animate      # with forecast errors
    python -m experiments.run_case 2 --scale 2 --kind added --animate mp4    # case 2, bigger added error
    python -m experiments.sweep --workers 8                  # case 7: all cases x error sizes x seeds
    python -m analysis.plots sweep results/sweep.csv         # headline plot: fair energy saved

Each flight is saved to `results/runs/<case>/<controller>__<errors>.npz` (reload with `Log.load`);
figures and animations go to `results/figures/`. `run_case` prints a table of metrics; the headline
one is the **fair energy** (battery energy corrected for height and speed gained, see
[analysis/metrics.py](analysis/metrics.py)). MP4 needs ffmpeg; GIF always works.

## Using it from Python

```python
from flightlab import Simulator
from flightlab.model import params as P, trim_state
from flightlab.wind import ErrorModel, cases

case = cases.get("rising_air")                     # or a SCOPE number: cases.get(4)
errors = ErrorModel().sample(seed=1)               # same seed -> same forecast errors
sim = Simulator(case.forecast, errors)

s0, u_trim = trim_state(P.V_C)
log = sim.run(lambda t, s: u_trim, case.s0, case.goal, u0=u_trim)   # any policy(t, s) -> [throttle, alpha]
print(log.summary())

# or with a controller (it is a policy: mpc(t, s) -> u)
from flightlab.mpc import EnergyMPC
mpc = EnergyMPC(case.forecast, case.goal, u_trim)
log = sim.run(mpc, s0, case.goal, u0=u_trim)
log.ctrl = mpc.log()                               # lambda, solve time, plans, ... per MPC step
```

Make your own wind field from pieces (`Uniform`, `Bump`, `Shear`, `RouteChange`) or a `Custom` formula
written with CasADi math (`ca.exp`, `ca.tanh`, ...); see the top of
[flightlab/wind/forecast.py](flightlab/wind/forecast.py).

## Working in git

Each person works on a branch and opens a pull request; a teammate reviews before merging into `main`.

    git checkout main && git pull
    git checkout -b my-branch
    ... edit, then:  git add <files>  &&  git commit -m "what changed"
    git push -u origin my-branch          # then open the pull request on GitHub

## Deadlines

- 12/15: report, 5-minute video, peer evaluations
