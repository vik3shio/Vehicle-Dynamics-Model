# Vehicle Dynamics Model: extensions of the report's future applications

A MATLAB simulation study that starts from the report's 2-DOF bicycle model (Euler and RK4 integrators) and
works through its "Future Applications" section, plus additions for a control, navigation and planning focus.

- Findings and figures: [docs/RESEARCH_REPORT.md](docs/RESEARCH_REPORT.md)
- Insight-by-insight status and decisions: [docs/INSIGHTS_MAP.md](docs/INSIGHTS_MAP.md)
- Audit of the original report and code: [docs/BASELINE_AUDIT.md](docs/BASELINE_AUDIT.md)
- Literature leads (not yet checked against full text): [docs/REFERENCES.md](docs/REFERENCES.md)

## Requirements
- MATLAB R2024a or later.
- Control System Toolbox (for `pidtune`, `lqr`, `ss`). Everything else uses base MATLAB.
- Not needed: Optimization Toolbox (MPC uses its own projected-gradient QP), Statistics and Machine Learning
  Toolbox and Deep Learning Toolbox (the ML learners are hand-coded in `run_09`).

## Running
Run from the project folder. Each script needs `setup_paths` first, which adds `src/`, `scripts/` and
`tests/` to the path and creates `results/`.

```powershell
matlab -batch "addpath('C:/path/to/Vehicle Dynamics Model'); cd('C:/path/to/Vehicle Dynamics Model'); setup_paths; run('scripts/run_00_baseline_audit.m');"
```

Unit tests: `run('tests/test_core.m')` (8 checks: RK4 and Euler order, nonlinear model against the linear
model, Magic Formula slope, critical speed, friction table ordering).

## Layout
| Folder | Contents |
|---|---|
| `src/params/` | Vehicle parameters, scenario builder, friction table |
| `src/models/` | Linear and nonlinear bicycle models, tire force, critical speed |
| `src/integrators/` | Fixed-step Euler and RK4 |
| `src/analysis/` | Steady cornering solver, friction-limited cornering |
| `scripts/` | One script per insight, `run_00` to `run_12` |
| `tests/` | Core unit checks |
| `results/data/` | CSV outputs of every run |
| `results/figures/` | PNG figures of every run |
| `reference/original_github_code/` | The original code, unchanged, for comparison |
| `docs/` | Research report, insight map, baseline audit, references |

## Scripts
| Script | Insight |
|---|---|
| `run_00_baseline_audit.m` | Integrator and report checks (original bugs) |
| `run_01_passengers_weight.m` | Passengers, load and mass distribution |
| `run_02_friction_limit.m` | Surface, compound and speed limits |
| `run_03_geography_routes.m` | Synthetic routes: winter tires by geography |
| `run_04_aero.m` | Drag, coast-down, crosswind |
| `run_05_roll_lltd.m` | Roll dynamics, load transfer, LLTD |
| `run_06_numerics_stiff.m` | Stiff actuator lag and integrator stability |
| `run_07_yaw_control.m` | Direct yaw control: PI, PID, LQI |
| `run_08_ekf_friction.m` | EKF for sideslip and friction, excitation gate |
| `run_09_ml_friction.m` | ML friction estimation (MLP, kernel ridge) |
| `run_10_dlc_mpc.m` | Double lane change: pure pursuit, MPC, friction-aware planner |
| `run_11_monte_carlo.m` | Monte Carlo and tornado robustness |
| `run_12_race_car.m` | Race-car parameter set and balance sweep |

Results are reproducible: every stochastic step uses a fixed `rng` seed.

## Assumptions
Parameters marked [assumed] in `docs/RESEARCH_REPORT.md` are not measured values. Routes, friction
compound splits, aerodynamic coefficients and race-car parameters should be replaced with data when available.
