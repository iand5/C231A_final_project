# Energy-aware MPC for a small fixed-wing plane in wind

ME C231A / EE C220B final project (Fall 2026).

We compare a standard tracking MPC with an MPC that minimizes battery energy, for a 2D point-mass
model of the Skywalker X8 flying to a goal point through headwind, tailwind, and rising/sinking air.

- **The math** (model, energy, MPC problems, numbers): [docs/model_and_mpc.md](docs/model_and_mpc.md).
  This is the single source for the math; edit it directly.
- **The plan** (test cases, measurements, milestones, roles): [SCOPE.md](SCOPE.md).

## Layout

    docs/        the math (model_and_mpc.md)
    model/       X8 point-mass model (x8_params.py), cruise check (x8_trim.py),
                 RK4 step check (x8_modes.py)
    src/         simulator and controllers (to come)
    notebooks/   experiments and plots (to come)
    report/      technical report and figures (to come)

## Setup

    python -m venv .venv
    .venv\Scripts\activate        (Windows)   or   source .venv/bin/activate
    pip install -r requirements.txt

Check the model:

    cd model
    python x8_trim.py
    python x8_modes.py

## Deadlines

- 12/15: report, 5-minute video, peer evaluations
