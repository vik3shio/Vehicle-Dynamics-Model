# Baseline audit: the original report and MATLAB code

Scope: the report PDF in the project folder (`me-303---project-1-AoP4N6vvxBsgN6Dr.pdf`) and the code at
https://github.com/vik3shio/303, copied unchanged to `reference/original_github_code/`.
Reproduced by `scripts/run_00_baseline_audit.m`; core checks in `tests/test_core.m` (8/8 pass).

| # | Finding | Evidence | Status |
|---|---------|----------|--------|
| 1 | The RK4 update in the original code has weights that sum to 4/3, not 1. As written, its error does not shrink with dt (order 0, error about 0.144 at every step size). It is worse than Euler, which contradicts the report's claim that RK4 is more accurate. | `results/data/00_integrator_errors.csv`, `results/figures/00_integrator_audit.png` | Verified |
| 2 | The as-written RK4 matches the exact solution of x' = (4/3) f to within 9.3e-6, so it solves a different equation. Textbook RK4 has measured order 4.02. | same | Verified |
| 3 | Euler has measured order 0.98, as expected. | same | Verified |
| 4 | `eulerperformace.m` hard-codes A(2,1) = -0.0113. The correct value depends on speed: -0.0424 at 20 km/h, -0.00848 at 100 km/h. The largest eigenvalue real part at 100 km/h is -0.618 correct vs -0.544 with the constant. | `run_00` section D | Verified |
| 5 | The report's "lateral acceleration" plots show lateral velocity v. The code plots `x(3,:)`, which is v. | code inspection | Verified |
| 6 | The report says 0.1 rad steer at 96 km/h is "just under 1 g". Its own linear model gives ay = 2.01 g at 75 km/h and 0.1 rad (yaw rate 0.95 rad/s, sideslip -28.6 deg); the kinematic estimate u^2 delta / L is 1.79 g. With the Magic Formula tire, the normal-cornering limit at 75 km/h is delta about 0.026 rad and ay_max = 0.57 g (mu g = 0.85 g). At 0.1 rad the tire is in drift (beta = -72 deg). | `run_00` section E; `results/data/00_steady_ay_vs_steer.csv` | Verified |
| 7 | Critical speed 228.1 km/h is reproduced analytically (u_c = L sqrt(Cf Cr / (m (a Cf - b Cr)))) and numerically (det A = 0). | `run_00` section C; `tests/test_core.m` | Verified |
| 8 | Sign convention of the trajectory equations: the report's eqs (6)-(7) use (y' - a psi') for the front axle, while `steering.m` uses (v + a r). The code is internally consistent with the bicycle model; the report's displayed equations need correcting. | code inspection | Verified (report wording not changed) |
| 9 | `eulerperformace.m` has a legend/plot mismatch and resets `x = zeros;` inside a loop. | code inspection | Verified |
| 10 | The original model's default steer is a 0.1 rad step; in a crosswind study this spins the car. In this project the default steer is 0, and steps are set explicitly per scenario. | `src/params/make_scenario.m` | Fixed in this project |

Consequence for the new project: all integrators are re-implemented in `src/integrators/` and tested
(RK4 order 4, Euler order 1). Report numbers are reproduced only where they are correct; wrong ones are
listed above and not carried forward.
