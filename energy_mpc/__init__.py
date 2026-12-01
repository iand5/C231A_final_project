"""Energy-aware MPC for a small fixed-wing UAV in wind (C231A final project).

Layout (see README.md):
    model/        X8 numbers, CasADi equations of motion, trim
    wind/         forecast pieces, forecast errors, test cases, field check
    simulator.py  flies the plane through the true wind
    mpc/          baseline and energy-aware MPC (to come)
"""
from .simulator import Log, Simulator
