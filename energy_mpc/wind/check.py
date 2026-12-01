"""
Check a forecast field: is it defined and smooth everywhere on the route, and is it too strong for the
X8 once the forecast errors are added? Optionally plot it.

Run:  python -m energy_mpc.wind.check              (all cases, plots in results/wind/)
      python -m energy_mpc.wind.check headwind     (one case)
"""
import sys
from pathlib import Path

import numpy as np

from ..model import params as P
from . import cases
from .errors import ErrorModel


def check_field(field, x_range=(0.0, cases.ROUTE_LENGTH), z_range=(P.Z_MIN, P.Z_MAX),
                errors=ErrorModel(), n=(151, 57)):
    """Return (stats, problems). Worst case adds 2 sigma of scale and added error."""
    xs, zs = np.linspace(*x_range, n[0]), np.linspace(*z_range, n[1])
    WX, WZ = field.grid(xs, zs)
    problems = []
    if not (np.all(np.isfinite(WX)) and np.all(np.isfinite(WZ))):
        problems.append("ERROR: wind is NaN/inf somewhere (not defined everywhere)")
    _, J = field(np.mean(x_range), np.mean(z_range))
    if not np.all(np.isfinite(J)):
        problems.append("ERROR: wind derivative is NaN/inf (not smooth)")

    sx = 1 + 2 * errors.sigma_eps[0]
    sz = 1 + 2 * errors.sigma_eps[1]
    stats = {
        "max headwind [m/s]": max(0.0, -WX.min()),
        "max tailwind [m/s]": max(0.0, WX.max()),
        "max rising air [m/s]": max(0.0, WZ.max()),
        "max sinking air [m/s]": max(0.0, -WZ.min()),
    }
    worst_head = sx * stats["max headwind [m/s]"] + 2 * errors.sigma_e[0]
    worst_sink = sz * stats["max sinking air [m/s]"] + 2 * errors.sigma_e[1]
    worst_rise = sz * stats["max rising air [m/s]"] + 2 * errors.sigma_e[1]
    stats["worst headwind with errors [m/s]"] = worst_head
    stats["worst sinking air with errors [m/s]"] = worst_sink

    if worst_head >= P.V_MIN:
        problems.append(f"WARNING: headwind can reach {worst_head:.1f} m/s >= V_min = {P.V_MIN} m/s; "
                        "a slow plane would stop making progress")
    if worst_sink >= P.MAX_CLIMB:
        problems.append(f"ERROR: sinking air can reach {worst_sink:.1f} m/s >= max climb "
                        f"{P.MAX_CLIMB} m/s; the plane cannot hold altitude")
    if worst_rise > P.MIN_SINK:
        problems.append(f"note: rising air above {P.MIN_SINK} m/s lets the plane climb with the "
                        "motor off")
    return stats, problems


def plot_field(field, title="", path=None, x_range=(0.0, cases.ROUTE_LENGTH), z_range=(0.0, 300.0),
               goal=None):
    """Colors: vertical wind. Arrows: wind direction and size."""
    import matplotlib.pyplot as plt
    xs, zs = np.linspace(*x_range, 121), np.linspace(*z_range, 61)
    WX, WZ = field.grid(xs, zs)
    fig, ax = plt.subplots(figsize=(9, 3.6))
    lim = max(1e-6, np.abs(WZ).max())
    c = ax.pcolormesh(xs, zs, WZ, cmap="RdBu_r", vmin=-lim, vmax=lim, shading="auto")
    fig.colorbar(c, ax=ax, label="vertical wind w_z [m/s]")
    sk = (slice(None, None, 6), slice(None, None, 10))
    X, Z = np.meshgrid(xs, zs)
    ax.quiver(X[sk], Z[sk], WX[sk], WZ[sk], angles="xy", scale_units="xy", scale=0.1, width=0.002)
    if goal is not None:
        ax.plot(*goal, "k*", ms=12, label="goal")
        ax.legend(loc="upper left")
    ax.set(xlabel="x [m]", ylabel="z [m]", title=title)
    fig.tight_layout()
    if path:
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(path, dpi=120)
        plt.close(fig)
    return fig


def main(names):
    for name in names or list(cases.CASES):
        case = cases.get(name)
        stats, problems = check_field(case.forecast)
        print(f"\n{case.name}: {case.description}")
        for k, v in stats.items():
            print(f"    {k:38s} {v:6.2f}")
        for p in problems:
            print("    " + p)
        out = Path("results/wind") / f"{case.name}.png"
        plot_field(case.forecast, case.description, out, goal=case.goal)
        print(f"    plot: {out}")


if __name__ == "__main__":
    main(sys.argv[1:])
