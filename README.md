# Energy-aware MPC for a small fixed-wing plane in wind

ME C231A / EE C220B final project (Fall 2026).

We compare a standard tracking MPC with an MPC that minimizes battery energy, for a 2D
point-mass fixed-wing plane flying through known headwind, tailwind, and rising/sinking air.

**The math (model, energy, MPC problems, numbers): [docs/model_and_mpc.md](docs/model_and_mpc.md).**
This is the single source for the math; edit it directly.

See [SCOPE.md](SCOPE.md) for the original scope, test cases, and milestones (some decisions there
are superseded by the math page: NMPC for both controllers, Skywalker X8, throttle input).

## Planned layout

    docs/        the math (model_and_mpc.md)
    model/       Skywalker X8 parameters and model (x8_params.py), trim and mode checks
                 (python x8_trim.py, python x8_modes.py)
    params/      plane parameters and wind fields
    src/         model, simulator, controllers
    notebooks/   experiments and plots
    report/      technical report and figures

## Setup

    python -m venv .venv
    .venv\Scripts\activate        (Windows)   or   source .venv/bin/activate
    pip install -r requirements.txt

## Deadlines

- 11/22: 1-page overview
- 12/15: report, video, peer evaluations
