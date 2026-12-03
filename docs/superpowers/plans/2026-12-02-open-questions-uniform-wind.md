# Open-Question Tests in Uniform Wind Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** One runnable script per open question (docs/model_and_mpc.md, "Open questions to test") that flies still air, a 6 m/s headwind and an 8 m/s tailwind, and writes a table and figures; then the written findings.

**Architecture:** Three small additive changes to existing code (τ option, limit-breach metrics, goal override for uniform cases). A shared helper `experiments/open_questions/common.py` describes each flight as a frozen `Flight`, flies them in parallel with a cache keyed on every setting, and computes clean-pair savings. Each `qN_*.py` only lists its flights and analyses the rows/logs.

**Tech Stack:** Python 3.13, NumPy, CasADi 3.6.7 + IPOPT, matplotlib, pytest. Existing `fly()` (`experiments/run_case.py`), `metrics()` (`analysis/metrics.py`), `Log` (`energy_mpc/simulator.py`), `best_energy_per_meter` (`energy_mpc/model/speed_to_fly.py`).

**Spec:** `docs/superpowers/specs/2026-12-02-open-questions-uniform-wind-design.md`

## Global Constraints

- Branch `eric/uniform-wind-tests` (off `controllers`). Do not modify Ian's files beyond the additive changes in Tasks 1-3.
- Python env: `C:\Users\leema\AppData\Local\Temp\claude\cae0c8e39d7d0703\fef7f972-9097-4450-91f1-0db97e06bf22\scratchpad\venv` (written `$PY` below). casadi must be 3.6.7 (3.8.2's IPOPT DLL is blocked on this machine). Run everything from the repo root with `$PY -m ...`.
- Cases: `still_air`, `headwind` (6 m/s), `tailwind` (8 m/s). Actuator lag on unless stated.
- Errors: `ErrorModel` defaults (σ_ε = 0.2, σ_e = 0.5/0.3 m/s), τ = 30 s, seeds 1-5 (Q4: seeds 1-3).
- **No still-air scale-only flights.** The scale error multiplies the forecast wind, which is zero in still air, so such flights are identical to the perfect-forecast flight. Q1 flies still air with a perfect forecast only; Q6 flies still air with kinds "added" and "both" only. (Added error still applies in still air, so those stay.)
- If the scratchpad venv above no longer exists, create `.venv` in the repo root (git-ignored): `python -m venv .venv`, then `pip install numpy scipy matplotlib casadi==3.6.7 pytest` and `pip install -e .` (skip `requirements.txt`: its Jupyter fails on Windows long paths).
- A flight **fails** if it did not reach the goal or is not `within limits`. `within limits` = no limit exceeded continuously for longer than one control step, `P.DT` = 0.5 s. Limits: `Z_MIN` 20 m, `Z_MAX` 300 m, `|γ| ≤ GAMMA_MAX` (30°), `V ≥ V_MIN` (10.6 m/s).
- Savings are computed only over pairs where both flights are clean; failures per controller are always shown. Pairs are never dropped silently.
- Reference values (forecast wind → λ table): headwind 9.2 J/m, still air 5.1 J/m, tailwind 3.0 J/m; use `best_energy_per_meter(wx)` rather than hard-coding.
- Runs and figures go to `results/open_questions/` (git-ignored). Code, tests and `docs/open_questions_uniform_wind.md` are committed.
- Commits end with `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`. Do not push.

## Review Focus

1. **First energy-MPC solve fails** → `MPCBase.log()` takes keys from the first row, so `lambda`/`gain_plan` may be missing from `log.ctrl`. Q1/Q5 analysis must treat missing keys as NaN, not crash. Test in Task 4 (`test_progress_active_fraction_missing_keys`).
2. **Flight ends early** (`t_end`, ground, NaN) → counted as a failure, excluded from savings, and still plotted without crashing. Test in Task 4 (`test_clean_savings_counts_failures`).
3. **Stale cache** → two flights differing in any single field (τ, a controller kwarg, a case kwarg, `t_end`) must get different labels. Test in Task 4 (`test_label_unique_per_setting`).
4. **A worker raises** (solver error) → `run_all` records a row with `error` set, keeps going, and prints the count of errors at the end. Test in Task 4 (`test_run_all_survives_worker_error`).
5. **Labels as Windows file names** → floats like 0.35 and negative values (goal_dz = -30) produce names with only `[A-Za-z0-9._=-]`. Test in Task 4 (`test_label_is_safe_filename`).

---

### Task 1: τ option for flights

**Files:**
- Modify: `experiments/run_case.py` (`fly`, `run_path`, `main`)
- Test: `tests/test_open_questions.py` (new file; later tasks add to it)

**Interfaces:**
- Produces: `fly(case_name, controller, seed=None, scale=1.0, kind="both", lag=True, t_end=600.0, case_kwargs=None, controller_kwargs=None, save=True, tag="", tau=30.0) -> Log`; `log.meta["tau"]` set. `run_path(..., tau=30.0)` adds `_tau{tau:g}` to the label only when `tau != 30.0` (existing file names unchanged). CLI `--tau` (float, default 30).

- [ ] **Step 0: Point the venv at this checkout**

Run: `$PY -m pip install -e . -q && $PY -m pip show casadi | grep Version`
Expected: `Version: 3.6.7`

- [ ] **Step 1: Write the failing tests**

```python
def test_error_model_tau_passed_through():
    from experiments.run_case import error_model
    assert error_model(1.0, "both", tau=10.0).tau == 10.0

def test_run_path_tau_label():
    from experiments.run_case import run_path
    assert "tau" not in run_path("headwind", "energy", 1, 1.0, "both").name
    assert "_tau120" in run_path("headwind", "energy", 1, 1.0, "both", tau=120.0).name

def test_fly_records_tau():
    from experiments.run_case import fly
    log = fly("headwind", "baseline", seed=1, tau=10.0, t_end=2.0, save=False)
    assert log.meta["tau"] == 10.0
```

- [ ] **Step 2:** `$PY -m pytest tests/test_open_questions.py -v` → the last two FAIL (unexpected keyword `tau`).
- [ ] **Step 3:** Add `tau` to `fly` (pass to `error_model(scale, kind, tau)`, store in `meta`), to `run_path` (keyword after `tag`), and `--tau` to `main` (passed to `fly`).
- [ ] **Step 4:** `$PY -m pytest -q` → all pass (26 existing + 3 new).
- [ ] **Step 5: Commit** `git add experiments/run_case.py tests/test_open_questions.py && git commit -m "Add tau (error correlation time) option to fly and run_case"`

### Task 2: Limit-breach metrics

**Files:**
- Modify: `analysis/metrics.py` (`metrics`, new `limit_breaches`)
- Test: `tests/test_open_questions.py`

**Interfaces:**
- Produces: `limit_breaches(log, tol=P.DT) -> dict` with keys `"time below Z_MIN [s]"`, `"time above Z_MAX [s]"`, `"time |gamma| over max [s]"`, `"time below V_min [s]"`, `"longest limit breach [s]"`, `"within limits"` (bool: longest continuous breach of any limit ≤ `tol`). Times use the log's own substep `t[1]-t[0]` and skip row 0. `metrics(log)` includes all of these (the existing `"time below V_min [s]"` key keeps its name and value).

- [ ] **Step 1: Write the failing tests** — build synthetic `Log`s (helper `_log(z=None, V=None, gam=None, dt=0.02, n=500)` filling the other arrays with zeros, `end="goal"`, `goal=(1500, 100)`):

```python
def test_short_dip_is_within_limits():
    z = np.full(500, 100.0); z[100:120] = 19.0           # 0.4 s below Z_MIN
    b = limit_breaches(_log(z=z))
    assert b["time below Z_MIN [s]"] == pytest.approx(0.4, abs=0.021)
    assert b["within limits"] is True

def test_long_dip_breaks_limits():
    z = np.full(500, 100.0); z[100:130] = 19.0           # 0.6 s
    assert limit_breaches(_log(z=z))["within limits"] is False

def test_steep_climb_breaks_limits():
    g = np.zeros(500); g[200:260] = np.deg2rad(31)      # 1.2 s
    b = limit_breaches(_log(gam=g))
    assert b["longest limit breach [s]"] == pytest.approx(1.2, abs=0.021)
    assert b["within limits"] is False

def test_metrics_contains_breach_keys():
    m = metrics(_log())
    assert m["within limits"] is True and "time above Z_MAX [s]" in m
```

- [ ] **Step 2:** run → FAIL (`limit_breaches` not defined).
- [ ] **Step 3:** Implement `limit_breaches` in `analysis/metrics.py`; longest continuous run via run-lengths of the boolean mask. Call it from `metrics` and merge.
- [ ] **Step 4:** `$PY -m pytest -q` → all pass.
- [ ] **Step 5: Commit** `"Report time past each limit and a within-limits flag in metrics"`

### Task 3: Goal override for the uniform cases

**Files:**
- Modify: `energy_mpc/wind/cases.py` (`still_air`, `headwind`, `tailwind`)
- Test: `tests/test_open_questions.py`

**Interfaces:**
- Produces: `still_air(goal_dz=0.0)`, `headwind(speed=6.0, goal_dz=0.0)`, `tailwind(speed=8.0, goal_dz=0.0)`; goal = `(ROUTE_LENGTH, Z_CRUISE + goal_dz)`; description gains `f", goal {goal_dz:+g} m"` only when `goal_dz != 0`. Usable through `fly(..., case_kwargs={"goal_dz": 30.0})`.

- [ ] **Step 1: Failing test**

```python
def test_goal_dz():
    from energy_mpc.wind import cases
    assert cases.get("headwind").goal == (1500.0, 100.0)
    assert cases.get("headwind", goal_dz=-30.0).goal == (1500.0, 70.0)
    assert cases.get(3, goal_dz=30.0).goal == (1500.0, 130.0)
```

- [ ] **Step 2:** run → FAIL. **Step 3:** implement. **Step 4:** `$PY -m pytest -q` → all pass.
- [ ] **Step 5: Commit** `"Let the uniform-wind cases move the goal altitude"`

### Task 4: Shared helper `common.py`

**Files:**
- Create: `experiments/open_questions/__init__.py` (empty), `experiments/open_questions/common.py`
- Test: `tests/test_open_questions.py`

**Interfaces:**
- Consumes: `fly(..., tau=)`, `metrics()` with breach keys, `case_kwargs={"goal_dz": ...}`.
- Produces:
  - `ROOT = Path("results/open_questions")`; `CASES = ("still_air", "headwind", "tailwind")`; `FORECAST_WX = {"still_air": 0.0, "headwind": -6.0, "tailwind": 8.0}`; `SEEDS = (1, 2, 3, 4, 5)`.
  - `@dataclass(frozen=True) class Flight`: `case: str`, `controller: str`, `seed: int | None = None`, `scale: float = 1.0`, `kind: str = "both"`, `tau: float = 30.0`, `lag: bool = True`, `t_end: float = 600.0`, `case_kwargs: tuple = ()`, `controller_kwargs: tuple = ()` (both sorted `(key, value)` tuples), `variant: str = ""`. Methods: `label() -> str` (deterministic, every field except `variant`, safe file name; `seed=None` or `scale=0` → `"perfect"`), `path() -> Path` = `ROOT / "runs" / case / f"{label}.npz"`, `settings() -> dict` (flat, for table rows).
  - `fly_one(f: Flight, fresh=False) -> dict`: load `f.path()` if it exists and not `fresh`, else `fly(..., save=False)` and `log.save(f.path())`; returns `f.settings() | metrics(log) | {"lambda mean [J/m]", "progress active [-]"}` plus `"error": ""`.
  - `run_all(flights, workers=8, fresh=False) -> list[dict]`: `ProcessPoolExecutor`; on exception returns `f.settings() | {"error": str(err)}`; prints progress like `sweep.py`; prints `"N errors"` at the end.
  - `load_log(f: Flight) -> Log`.
  - `progress_active_fraction(log, dd_min=P.DD_MIN, tol=0.5) -> float`: fraction of steps where `gain_plan ≤ dd_min + tol`, counting only steps with `d0 > dd_min + P.R_G/2` (d0 from `ctrl["plan_S"][:, 0, :]` and `log.goal`); NaN if `gain_plan` missing.
  - `failed(row) -> bool`: `row["error"] or not row["reached goal"] or not row["within limits"]`.
  - `clean_savings(rows, group_by: tuple[str, ...]) -> list[dict]`: groups by `group_by`, pairs each energy row with the baseline row of the same group and seed; per (group, variant) returns `group_by` values, `variant`, `"pairs clean"`, `"mean saving [%]"` (fair energy, `100*(base-energy)/base`), `"savings per seed"`, `"baseline failures"`, `"energy failures"`.
  - `write_table(rows, path)`: CSV, union of keys, folders created.
  - `parser(description) -> argparse.ArgumentParser` with `--workers` (default 8), `--fresh`, `--quick`.
  - `QUICK_T_END = 40.0`: in `--quick` mode scripts fly one case (headwind), seed 1, `t_end=QUICK_T_END` (flights end at `t_end`, which is fine for a smoke run).

- [ ] **Step 1: Failing tests** (pure functions; no real flights except one 2-second flight):

```python
def test_label_unique_per_setting():
    base = Flight("headwind", "energy", seed=1)
    variants = [replace(base, tau=10.0), replace(base, t_end=40.0), replace(base, scale=2.0),
                replace(base, kind="scale"), replace(base, lag=False),
                replace(base, case_kwargs=(("goal_dz", 30.0),)),
                replace(base, controller_kwargs=(("eta_ref", 0.35),))]
    labels = {f.label() for f in [base, *variants]}
    assert len(labels) == 1 + len(variants)

def test_label_is_safe_filename():
    f = Flight("tailwind", "energy", seed=2, case_kwargs=(("goal_dz", -30.0),),
               controller_kwargs=(("eta_ref", 0.35), ("update_lambda", False)))
    assert re.fullmatch(r"[A-Za-z0-9._=-]+", f.label())

def test_perfect_label():
    assert "perfect" in Flight("headwind", "baseline").label()
    assert Flight("headwind", "baseline", seed=3, scale=0.0).label() == Flight("headwind", "baseline").label()

def test_clean_savings_counts_failures():
    rows = [_row("baseline", 1, 1000), _row("energy", 1, 900),
            _row("baseline", 2, 1000), _row("energy", 2, 800, reached=False),
            _row("baseline", 3, 1000, within=False), _row("energy", 3, 950)]
    (s,) = clean_savings(rows, ("case",))
    assert s["pairs clean"] == 1 and s["mean saving [%]"] == pytest.approx(10.0)
    assert s["energy failures"] == 1 and s["baseline failures"] == 1

def test_progress_active_fraction_missing_keys():
    log = _log(); log.ctrl = {"t": np.arange(3.0)}
    assert np.isnan(progress_active_fraction(log))

def test_run_all_survives_worker_error():
    rows = run_all([Flight("no_such_case", "energy")], workers=1)
    assert rows[0]["error"]
```

(`_row(controller, seed, fair, reached=True, within=True)` builds a dict with `case="headwind"`, `variant=""`, `error=""`, `"fair energy [J]"`, `"reached goal"`, `"within limits"`.)

- [ ] **Step 2:** run → FAIL (import error).
- [ ] **Step 3:** implement `common.py` per the interfaces.
- [ ] **Step 4:** `$PY -m pytest -q` → all pass.
- [ ] **Step 5: Commit** `"Shared helper for the open-question scripts: flights, cache, clean savings"`

### Task 5: Q1 — does the λ update work?

**Files:** Create `experiments/open_questions/q1_lambda.py`; Test `tests/test_open_questions.py`

**Interfaces:**
- Consumes: Task 4. `best_energy_per_meter(wx)`.
- Produces: `flights(quick=False) -> list[Flight]` (phase 1), `oracle_flights(baseline_rows, quick=False) -> list[Flight]` (phase 2), `main(argv=None)`.

Phase 1, for each case and each error setting in {perfect, scale-only seeds 1-5} (still air: perfect only): baseline; energy `variant="updating"`; energy `variant="fixed 5.11"` (`update_lambda=False, lam0=5.11`); energy `variant="fixed forecast"` (`update_lambda=False, lam0=best_energy_per_meter(FORECAST_WX[case])`). Phase 2: energy `variant="oracle"` with `lam0` = `best_energy_per_meter(mean(log.w[:, 0]))` from the matching baseline flight (same case, seed), `update_lambda=False`; only for the scale-error flights of headwind and tailwind (10 flights; with a perfect forecast the oracle equals "fixed forecast").

Outputs in `results/open_questions/q1/`: `table.csv` (all rows), `savings.csv` (`clean_savings(rows, ("case", "kind"))`), `lambda.png` (λ vs time for `updating`, one panel per case; dashed lines at the forecast value and, for scale-error runs, the oracle value; one thin line per seed).

- [ ] **Step 1: Failing tests**

```python
def test_q1_flights():
    fl = q1.flights()
    assert len(fl) == 2 * 6 * 4 + 1 * 4                 # still air: perfect only
    assert not any(f.case == "still_air" and f.seed is not None for f in fl)
    assert {f.variant for f in fl if f.controller == "energy"} == {"updating", "fixed 5.11", "fixed forecast"}
    assert all(f.kind == "scale" for f in fl if f.seed is not None)
    assert len(q1.flights(quick=True)) == 4 * 2      # headwind: perfect + seed 1

def test_q1_fixed_forecast_lambda():
    f = next(f for f in q1.flights() if f.case == "headwind" and f.variant == "fixed forecast")
    assert dict(f.controller_kwargs)["lam0"] == pytest.approx(9.2, abs=0.1)
```

- [ ] **Step 2:** run → FAIL. **Step 3:** implement. **Step 4:** tests pass.
- [ ] **Step 5: Smoke run** `$PY -m experiments.open_questions.q1_lambda --quick --workers 4` → prints a savings table, writes `results/open_questions/q1/lambda.png`, `0 errors`. Look at the figure.
- [ ] **Step 6: Commit** `"Q1 script: lambda update vs fixed and oracle lambda"`

### Task 6: Q2 (η_ref) and Q3 (window length)

**Files:** Create `q2_eta_ref.py`, `q3_window.py`; Test `tests/test_open_questions.py`

**Interfaces:** each `flights(quick=False) -> list[Flight]`, `main(argv=None)`.

- Q2: perfect forecast, each case: baseline, energy with `eta_ref` ∈ {0.35, 0.45, 0.6} (`variant=f"eta {v}"`). Extra columns: `"max |z - z_G| [m]"`, and `"fair energy at own eta [J]"` from `metrics(log, eta_ref=v)["fair energy [J]"]` (the default `"fair energy [J]"` stays at 0.45). Figure: altitude vs x per case, one line per η_ref.
- Q3: perfect forecast, each case: baseline and energy with `N` ∈ {10, 20, 40} for both (`variant=f"N {n}"`; savings pair baseline and energy with equal N, so group by `("case", "variant")`). Figure: fair energy and max solve time vs N.

- [ ] **Step 1: Failing tests** — `len(q2.flights()) == 3 * 4`; `len(q3.flights()) == 3 * 2 * 3`; every Q3 baseline has the same `N` as some energy flight in its case.
- [ ] **Steps 2-4:** fail, implement, pass.
- [ ] **Step 5: Smoke** both with `--quick` → `0 errors`, figures written.
- [ ] **Step 6: Commit** `"Q2 and Q3 scripts: eta_ref and window-length sensitivity"`

### Task 7: Q4 (goal reliability) and Q7 (stability)

**Files:** Create `q4_goal.py`, `q7_stability.py`; Test `tests/test_open_questions.py`

- Q4: each case × `goal_dz` ∈ {+30, −30} × {perfect, errors kind "both" seeds 1-3} × both controllers (3 seeds: the question is mostly yes/no). Table columns already in metrics (`reached goal`, `final distance to goal [m]`, `final altitude error [m]`, `within limits`). Figure: altitude vs x, one panel per (case, goal_dz).
- Q7: perfect forecast, each case × lag ∈ {True, False} × both controllers. Extra columns over the second half of each flight's time: `"std V, 2nd half [m/s]"`, `"std z, 2nd half [m]"`, `"V oscillations, 2nd half"` (method: builder's call; state it in the module docstring). Figure: V and z vs time.

- [ ] **Step 1: Failing tests** — `len(q4.flights()) == 3 * 2 * 4 * 2`; `len(q7.flights()) == 3 * 2 * 2`; `q7.second_half_stats(log)` on a synthetic log with constant V and z returns zeros.
- [ ] **Steps 2-4:** fail, implement, pass. **Step 5:** smoke both `--quick`. **Step 6: Commit** `"Q4 and Q7 scripts: goal reliability and stability"`

### Task 8: Q6 — forecast error

**Files:** Create `q6_forecast_error.py`; Test `tests/test_open_questions.py`

- Flights: each case × kind ∈ {scale, added, both} (still air: added and both only) × scale ∈ {0.5, 1, 2} × seeds 1-5 × both controllers; plus perfect (scale 0) once per case × controller; plus τ ∈ {10, 120} for kind "both", scale 1, seeds 1-5 (τ = 30 is already in the main grid).
- Outputs: `table.csv`; `savings.csv` = `clean_savings(rows, ("case", "kind", "scale", "tau"))`; `saving_vs_error.png` (one panel per case, a line per kind, dots per seed, x = error scale, failures annotated); `saving_vs_tau.png`.

- [ ] **Step 1: Failing test** — `len(q6.flights()) == 2*3*3*5*2 + 1*2*3*5*2 + 3*2 + 3*2*5*2` (= 180 + 60 + 6 + 60 = 306); no duplicate labels; no still-air flight with kind "scale" and scale > 0.
- [ ] **Steps 2-4:** fail, implement, pass. **Step 5:** smoke `--quick`. **Step 6: Commit** `"Q6 script: forecast-error and tau sweep"`

### Task 9: Q5 — does the cost match the metric?

**Files:** Create `q5_cost_metric.py`; Test `tests/test_open_questions.py`

- No new flights: reads `results/open_questions/q1/table.csv`, `q2/table.csv`, `q6/table.csv` and the cached logs; tells the user which script to run first if a table is missing.
- Per flight: battery vs fair energy and their difference; `final altitude error [m]`; `time_near_vmin(log, margin=0.5) -> float` (s with V < V_MIN + 0.5); `energy_after_plan_passes_goal(log) -> float` (J used after the first MPC step whose planned final x ≥ x_G; 0 if never). Figure: battery vs fair scatter, coloured by controller.

- [ ] **Step 1: Failing tests** — synthetic logs: `time_near_vmin` with V = 10.9 for 1 s → 1.0; `energy_after_plan_passes_goal` with a ctrl `plan_S` crossing x_G at step k → `E_b[-1] - E_b[at step k]`; a log without `plan_S` → NaN.
- [ ] **Steps 2-4:** fail, implement, pass. **Step 5:** smoke after Q1/Q2/Q6 quick runs. **Step 6: Commit** `"Q5 script: battery vs fair energy, time near V_min, energy past the goal"`

### Task 10: Full runs and written findings

**Files:** Create `docs/open_questions_uniform_wind.md`; Modify `README.md` (one line under "Layout" for `experiments/open_questions/`).

- [ ] **Step 1:** Run full: q1, q2, q3, q4, q7, q6 (each with `--workers 12`, in the background), then q5. Expected: each prints `0 errors` (any errors are reported, not hidden).
- [ ] **Step 2:** For each question, write a section: the question, what was run (link the script), the result with numbers from the tables, the figure path, and the answer, compared against the prediction in the design ("What uniform wind predicts"). Every number must come from a CSV produced in Step 1.
- [ ] **Step 3:** If Q1/Q6 confirm λ settles at the forecast value and the saving is ≈ 0, add a closing section proposing option B (measured-energy λ) to the team, and remind Eric (Eric asked to be reminded).
- [ ] **Step 4:** `$PY -m pytest -q` → all pass.
- [ ] **Step 5: Commit** `"Findings: open questions in uniform horizontal wind"`
