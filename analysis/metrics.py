"""
Performance metrics for one flight, and a side-by-side table.

The headline number is the FAIR ENERGY: battery energy used, corrected for the stored (height and
speed) energy the plane gained or lost between start and finish, priced at the same exchange rate
eta_ref the energy MPC uses:

    E_fair = E_battery - (E_end - E_start) / eta_ref,      E = m g z + 1/2 m V^2

Without the correction a controller could "save" battery by arriving lower or slower (the goal
region has a 20 m radius: 20 m of height is about 660 J, roughly 9% of a 1.5 km trip).

    from analysis.metrics import metrics, table
    print(table({"Baseline_wind_optimized": log_b, "energy": log_e}))
"""
import numpy as np

from flightlab.model import params as P
from flightlab.model.dynamics import mech_energy


def _longest_run(mask):
    """Length (in samples) of the longest run of True in a boolean array."""
    best = cur = 0
    for b in mask:
        cur = cur + 1 if b else 0
        best = max(best, cur)
    return best


def limit_breaches(log, tol=P.DT):
    """Time spent past each limit, and whether the flight stayed within limits.

    Times use the log's own substep and skip row 0. `within limits` is True when no limit is
    exceeded continuously for longer than `tol` (one control step by default).
    """
    z, V, gam = log.s[1:, 1], log.s[1:, 2], log.s[1:, 3]
    dt = float(log.t[1] - log.t[0])
    masks = {
        "time below Z_MIN [s]": z < P.Z_MIN,
        "time above Z_MAX [s]": z > P.Z_MAX,
        "time |gamma| over max [s]": np.abs(gam) > P.GAMMA_MAX,
        "time below V_min [s]": V < P.V_MIN,
    }
    out = {k: float(np.sum(m) * dt) for k, m in masks.items()}
    longest = max(_longest_run(m) for m in masks.values()) * dt
    out["longest limit breach [s]"] = float(longest)
    out["within limits"] = bool(longest <= tol + 1e-9)
    return out


def metrics(log, eta_ref=P.ETA_REF):
    """Dictionary of metrics for one Log."""
    s, t, c = log.s, log.t, log.ctrl
    z, V, gam = s[:, 1], s[:, 2], s[:, 3]
    xG, zG = log.goal
    d = np.hypot(s[:, 0] - xG, z - zG)
    dE = float(mech_energy(z[-1], V[-1]) - mech_energy(z[0], V[0]))
    E_b = float(log.E_b[-1])
    E_fair = E_b - dE / eta_ref
    gained = float(d[0] - d[-1])
    u_cmd = log.u[1:]
    m = {
        "reached goal": log.reached,
        "end": log.end,
        "time [s]": float(t[-1]),
        "battery energy [J]": E_b,
        "stored energy change [J]": dE,
        "fair energy [J]": E_fair,
        "fair energy per meter [J/m]": E_fair / gained if gained > 0 else np.nan,
        "final distance to goal [m]": float(d[-1]),
        "final altitude error [m]": float(z[-1] - zG),
        "min airspeed [m/s]": float(V.min()),
        "max |gamma| [deg]": float(np.rad2deg(np.abs(gam).max())),
        "altitude range [m]": f"{z.min():.0f}-{z.max():.0f}",
        "throttle travel per minute [-]": float(np.abs(np.diff(u_cmd[:, 0])).sum() / (t[-1] / 60)),
        "mean throttle [-]": float(np.nanmean(log.u_act[1:, 0])),
    }
    m.update(limit_breaches(log))
    if c:
        st = np.asarray(c["solve_time"], float)
        m.update({
            "solve time mean [ms]": float(st.mean() * 1e3),
            "solve time max [ms]": float(st.max() * 1e3),
            "solver failures": int(np.sum(~np.asarray(c["success"], bool))),
            "max slack": float(np.nanmax(c["slack_max"])) if "slack_max" in c else np.nan,
        })
        if "lambda" in c:
            m["lambda mean [J/m]"] = float(np.mean(c["lambda"]))
    return m


def compare(logs, eta_ref=P.ETA_REF):
    """{name: metrics} for several logs, plus each one's fair-energy saving against every baseline
    present (controllers whose name starts with 'baseline')."""
    out = {name: metrics(log, eta_ref) for name, log in logs.items()}
    for b in [n for n in out if n.lower().startswith("baseline")]:
        base = out[b]["fair energy [J]"]
        for m in out.values():
            m[f"saved vs {b} [%]"] = 100 * (base - m["fair energy [J]"]) / base
    return out


def table(logs_or_metrics, eta_ref=P.ETA_REF):
    """Plain-text table, one column per controller."""
    first = next(iter(logs_or_metrics.values()))
    rows = logs_or_metrics if isinstance(first, dict) else compare(logs_or_metrics, eta_ref)
    names = list(rows)
    keys = list(dict.fromkeys(k for r in rows.values() for k in r))
    w = max(len(k) for k in keys)

    def fmt(v):
        if isinstance(v, (bool, np.bool_)):
            return "yes" if v else "no"
        if isinstance(v, (float, np.floating)):
            return f"{v:.3g}" if abs(v) < 100 else f"{v:.0f}"
        return str(v)
    cw = max(16, max(len(n) for n in names) + 2)
    lines = [" " * w + "".join(f"{n:>{cw}}" for n in names)]
    for k in keys:
        lines.append(f"{k:<{w}}" + "".join(f"{fmt(rows[n].get(k, '')):>{cw}}" for n in names))
    return "\n".join(lines)
