# Energy-aware MPC for a small fixed-wing plane in wind

ME C231A / EE C220B final project (Fall 2026).

We compare a standard tracking MPC with an MPC that minimizes battery energy, for a 2D point-mass
model of the Skywalker X8 flying to a goal point through wind whose forecast is wrong.

- **The math** (model, wind, energy, MPC problems, numbers): [docs/model_and_mpc.md](docs/model_and_mpc.md).
  This is the single source for the math; edit it directly.
- **The plan** (test cases, measurements, milestones, roles): [SCOPE.md](SCOPE.md).

## Layout

    energy_mpc/            the package (pip install -e .)
      model/               X8 numbers (params.py), CasADi equations of motion (dynamics.py), trim.py
      wind/                forecast pieces (forecast.py), drifting errors (errors.py),
                           test cases (cases.py), field check and plots (check.py)
      simulator.py         flies the plane through the true wind (forecast + errors)
      mpc/                 baseline and energy-aware MPC (to come)
      estimator.py         wind estimator, stretch goal (to come)
    experiments/           run_case.py, sweep.py (to come)
    analysis/              metrics and report plots (to come)
    tests/                 pytest checks of model, wind and simulator
    tools/                 x8_trim.py (cruise numbers), x8_modes.py (RK4 step check)
    results/               saved runs and plots (not in git)
    docs/  report/

How the pieces connect: the simulator flies the plane through the forecast **plus** the errors; the
MPCs only see the forecast (or, for the stretch goal, the estimator's prediction). The model and wind
are written once in CasADi, so the simulator and the MPCs use the same equations.

## Setup

    python -m venv .venv
    .venv\Scripts\activate        (Windows)   or   source .venv/bin/activate
    pip install -r requirements.txt
    pip install -e .

Check everything works:

    python -m pytest                       # model, wind and simulator tests
    python tools/x8_trim.py                # cruise numbers in the docs
    python -m energy_mpc.wind.check        # wind cases: sizes, warnings, plots in results/wind/

## Using it

```python
from energy_mpc import Simulator
from energy_mpc.model import params as P, trim_state
from energy_mpc.wind import ErrorModel, cases

case = cases.get("rising_air")                     # or a SCOPE number: cases.get(4)
errors = ErrorModel().sample(seed=1)               # same seed -> same forecast errors
sim = Simulator(case.forecast, errors)

s0, u_trim = trim_state(P.V_C)
log = sim.run(lambda t, s: u_trim, case.s0, case.goal)   # any policy(t, s) -> [throttle, alpha]
print(log.summary())
```

Make your own wind field from pieces (`Uniform`, `Bump`, `Shear`, `RouteChange`) or a `Custom` formula
written with CasADi math (`ca.exp`, `ca.tanh`, ...); see the top of
[energy_mpc/wind/forecast.py](energy_mpc/wind/forecast.py).

## Working in git

Each person works on a branch and opens a pull request; a teammate reviews before merging into `main`.

    git checkout main && git pull
    git checkout -b my-branch
    ... edit, then:  git add <files>  &&  git commit -m "what changed"
    git push -u origin my-branch          # then open the pull request on GitHub

## Deadlines

- 12/15: report, 5-minute video, peer evaluations
