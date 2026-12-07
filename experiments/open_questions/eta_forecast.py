"""Follow-up to Section 2.1 of the report: set eta_ref from the forecast wind instead of the fixed 0.45.

Rule, once before the flight, from the forecast the controller is given (steady wind: one value):
    V*      = best_speed(forecast wx, wz)                  the speed-to-fly table the wind baseline uses
    dt*     = level-flight throttle at V* in that wind      clipped to >= 0 (strong lift: motor off)
    eta_ref = marginal efficiency d(T V)/d(P_b) at (V*, dt*)   (flightlab.model.trim.eta_ref)

Flights: the 9 steady-wind cases.  Core wind cases: perfect forecast + error kind "both" x1 and x2, seeds
1-5.  Still air: perfect + kind "added" x1 and x2 (scaling a zero forecast does nothing).  Extra cases:
perfect + "both" x1.  Controllers: both baselines, the energy MPC at 0.45 (variant "eta 0.45") and at the
forecast value (variant "eta forecast").  All but the last are cached from Q1/Q6.  Savings against each
baseline over clean pairs, by (case, case_kwargs, kind, scale, tau) and variant, as in Q6.

    python -m experiments.open_questions.eta_forecast [--workers 8] [--fresh]
"""
from experiments.open_questions.common import (BASELINES, CORE_CASES, ENERGY, EXTRA_CASES, ROOT, SEEDS,
                                               Flight, forecast_wind, parser, run_all, savings_all,
                                               write_table)

OUT = ROOT / "eta_forecast"
GROUP = ("case", "case_kwargs", "kind", "scale", "tau")
FIXED, FORECAST = "eta 0.45", "eta forecast"


def eta_from_forecast(case, case_kwargs=()):
    """(eta_ref rounded to 4 places, best speed V*, level throttle dt* >= 0) for the case's forecast."""
    from experiments.open_questions.why import level_trim
    from flightlab.model.speed_to_fly import best_speed
    from flightlab.model.trim import eta_ref
    wx, wz = forecast_wind(case, case_kwargs)
    V = float(best_speed(wx, wz))
    dt = max(float(level_trim(V, wx, wz)[1]), 0.0)
    return round(float(eta_ref(V, dt)), 4), V, dt


def settings(case, extra):
    out = [dict(seed=None, kind="scale", scale=0.0)]
    if extra:
        return out + [dict(seed=s, kind="both", scale=1.0) for s in SEEDS]
    kind = "added" if case == "still_air" else "both"
    return out + [dict(seed=s, kind=kind, scale=sc) for sc in (1.0, 2.0) for s in SEEDS]


def flights():
    out = []
    for case, ck, extra in [(c, (), False) for c in CORE_CASES] + [(c, ck, True) for c, ck in EXTRA_CASES]:
        eta = eta_from_forecast(case, ck)[0]
        for st in settings(case, extra):
            one = dict(case=case, case_kwargs=ck, **st)
            out += [Flight(controller=b, **one) for b in BASELINES]
            out.append(Flight(controller=ENERGY, variant=FIXED, **one))
            out.append(Flight(controller=ENERGY, controller_kwargs=(("eta_ref", eta),), variant=FORECAST, **one))
    return out


def main(argv=None):
    args = parser(__doc__).parse_args(argv)
    etas = [{"case": c, "case_kwargs": dict(ck), **dict(zip(("eta_ref [-]", "best speed [m/s]",
                                                             "level throttle [-]"), eta_from_forecast(c, ck)))}
            for c, ck in [(c, ()) for c in CORE_CASES] + list(EXTRA_CASES)]
    write_table(etas, OUT / "eta.csv")
    rows = run_all(flights(), args.workers, args.fresh)
    write_table(rows, OUT / "table.csv")
    sav = savings_all(rows, GROUP)
    write_table(sav, OUT / "savings.csv")
    for e in etas:
        print(f"{e['case']:16s} {str(e['case_kwargs']):14s} eta_ref {e['eta_ref [-]']:.4f}")
    for s in sorted(sav, key=lambda s: (s["case"], str(s["case_kwargs"]), s["scale"], s["vs"], s["variant"])):
        print(f"{s['case']:16s} {str(s['case_kwargs']):14s} {s['kind']:5s} x{s['scale']:g}  vs {s['vs'][9:]:22s} "
              f"{s['variant']:12s} pairs {s['pairs clean']:2d}  saving {s['mean saving [%]']:7.2f} %  "
              f"extra {s['mean extra energy [J]']:7.0f} J  fails {s['baseline failures']}/{s['energy failures']}")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
