# Vehicle dynamics beyond the report: simulation study of the report's future applications

Companion to the original report (`me-303---project-1`). This project takes the bicycle model, the
Euler and RK4 integrators, and the MATLAB style of the original code, and works through the report's
"Future Applications" (Section 4.0), plus additions for a control, navigation and planning focus.
Every number below comes from a script in `scripts/` and a file in `results/`. Parameters marked
[assumed] are not measured values. Literature leads are in `REFERENCES.md`; none has been checked against
the full text in this project, so treat them as pointers, not citations.

## 1. Summary

- **The original code has bugs that change conclusions.** As written, its RK4 has weights summing to 4/3:
  it is less accurate than Euler, which contradicts the report. The hard-coded Euler matrix entry is wrong at other speeds (e.g. -0.0424 vs -0.0113 at 20 km/h). The plotted "lateral acceleration" is lateral velocity. The "1 g at 96 km/h"
  claim is inconsistent with the report's own linear model. Details: `docs/BASELINE_AUDIT.md`.
- **Real-world limits make the report's stability speed a knife-edge.** The report's car has a
  stability margin of 570 N (about 2% of the a Cf term). Sampling its uncertain parameters jointly,
  62 of 120 draws understeer, and 36 of the 58 that oversteer have a critical speed below 100 km/h.
- **Friction is the bottleneck, not the controller.** Yaw control reduces the dry yaw-rate error from
  0.163 to 0.035 rad/s (PID), but on ice the same controller still lets sideslip reach about 50 deg.
- **Sideslip and friction can be estimated, but only with excitation.** An EKF tracks a dry-to-ice step
  in 1.2 s during a steering sweep. On straight-line driving, friction is unobservable, and the ungated
  filter is confidently wrong. A persistence-of-excitation gate on predicted tire slip fixes this.
- **Learned friction estimators work in-distribution and fail quietly outside it.** Both learners reduce
  the error from 0.24 to 0.13 in-distribution, but are biased by about 0.10 when tire stiffness changes,
  and are worse than a constant without excitation.
- **Friction limits must be part of planning, not just control.** On ice (mu = 0.20), the nominal MPC, which assumes mu = 0.85, overshoots to a peak error of 6.7 m in a 3.5 m lane change at 60 km/h. A planner that stretches the maneuver to the friction-and-slip envelope cuts that to 1.7 m, but no ice variant completes the maneuver within 1 m.

## 2. Starting model and assumptions

Starting point: the report's linear 2-DOF bicycle (eqs. 2-5) with its Table 1 parameters, at 75 km/h.
Extensions are added only where the insight needs them, and each addition is justified in section 4.

| Quantity | Value | Source |
|---|---|---|
| Mass m | 1400 kg | report Table 1 |
| CG to front / rear axle a, b | 1.14 m, 1.33 m | report Table 1 |
| Cornering stiffness Cf, Cr | 25000, 21000 N/rad | report Table 1 |
| Yaw inertia Iz | 2420 kg m^2 | report Table 1 |
| Stability margin a Cf - b Cr | 570 N | derived |
| Friction mu (dry / wet / snow / ice) | 0.85 / 0.55 / 0.18 / 0.07 (summer); 0.80 / 0.55 / 0.30 / 0.20 (winter) | [assumed] compound split |
| Tire model | Magic Formula, C = 1.30, E = 0.97 | [assumed]; B fixed at reference load, stiffness scales with mu |
| Drag Cd, frontal area | 0.30, 2.2 m^2 | [assumed] |
| Side-force slope Cyb, centre of pressure | 0.8 /rad, 0.25 m behind CG | [assumed] |
| Roll stiffness, damping, mass, height, LLTD | 55 kN m/rad, 4 kN m s/rad, 1250 kg, 0.45 m, 0.5 | [assumed] |
| Actuator lag (yaw control) | 50 ms | [assumed] |

Integrators: classical RK4 (measured order 4.02) for all dynamic simulations, Euler (order 0.98) for
comparison, backward Euler and matrix exponential for stiff checks. All integrators are in `src/integrators/`.

## 3. Results by insight

### 3.1 Aerodynamics (report: "assumed negligible")
`run_04_aero.m`. At 100 km/h, drag is 312 N and rolling resistance 165 N, a road load of 13.2 kW. Drag is
65% of road load, so the tractive energy is 13.2 kWh/100 km. Coast-down from 120 to 60 km/h takes 57.6 s over
1378 m. A 9 m/s crosswind gust (1.5 s half-cosine pulse) at 100 km/h, with no driver correction, pushes the
car 2.2 / 3.2 / 4.2 m sideways in 10 s for gusts of 6 / 9 / 12 m/s. Drift grows with the centre-of-pressure distance behind the CG. For side-force slope 0.4 to 1.2 per rad, dcp = 0.25 m gives -1.7 to -4.7 m and dcp = 0.5 m gives -3.2 to -8.7 m (9 m/s gust, 100 km/h). Figures: `results/figures/04_coastdown.png`,
`04_crosswind_gust.png`.

### 3.2 Passengers and load transfer (report: "additional passengers")
`run_01_passengers_weight.m`. Seven load cases. The critical speed depends on how tire stiffness follows
axle load (exponent k). With k = 1 (stiffness proportional to load), no load case changes the critical
speed from 228 km/h. With k = 0 (stiffness independent of load):

| Load case | k = 0 | k = 0.8 | k = 1 |
|---|---|---|---|
| Driver only | 228.1 | 228.1 | 228.1 |
| Two rear passengers (+150 kg at 2.6 m) | 61.5 | 124.8 | 228.1 |
| 50 kg trunk load at 3.2 m | 86.4 | 155.3 | 228.1 |
| Two front passengers (+150 kg at 0.9 m) | none | 285.7 | 228.1 |
| EV battery pack (+300 kg at 1.4 m) | 95.4 | 169.6 | 228.1 |
| Lightweight (-150 kg) | 241.4 | 230.7 | 228.1 |

Concrete example: with two rear passengers and a k = 0 tire, the car would become unstable at 61.5 km/h,
a speed reached on ordinary roads. Whether that matters depends on k, which this report cannot measure. Per the
report's qualitative claim, rear weight produces oversteer, which holds in the k = 0 column.

### 3.3 Dynamic load transfer, roll and LLTD (report: "advanced suspension")
`run_05_roll_lltd.m`. Step steer 0.02 rad at 80 km/h with Magic Formula tires and roll dynamics.

- LLTD 0.35 / 0.50 / 0.65: steady roll 3.74 / 3.20 / 2.89 deg; yaw gain 14.6 / 11.3 / 10.0; front / rear axle load change 838/1556, 1023/1023, 1201/647 N.
- Roll stiffness 35 / 55 / 80 kN m/rad: steady roll 5.39 / 3.20 / 2.12 deg.
- Roll damping 2000 / 4000 / 8000: no visible change (overshoot about 0.7%). The steer step is too slow to
  excite the roll mode, so damping does not matter for this manoeuvre.
- Roll mode alone (abrupt 0.4 g): natural frequency 9.08 rad/s; damping ratio 0.18 / 0.37 / 0.73 gives
  overshoot 55.6 / 28.9 / 3.3%, matching the analytic values exactly.

Decision: LLTD and roll stiffness are kept at 0.5 and 55 kN m/rad [assumed]. The LLTD sweep is the design
lever: moving load transfer to the front reduces the yaw gain and adds understeer.

### 3.4 Road surface, friction and winter tires (report: "winter tires")
`run_02_friction_limit.m`. Friction-limited lateral acceleration (g) for eight surface and compound cases,
Magic Formula tire, at 30 / 50 / 70 / 90 / 110 / 120 km/h:

| Case | 30 | 50 | 70 | 90 | 110 | 120 |
|---|---|---|---|---|---|---|
| Dry, summer | 0.57 | 0.62 | 0.59 | 0.57 | 0.57 | 0.49 |
| Dry, winter | 0.57 | 0.59 | 0.56 | 0.52 | 0.49 | 0.48 |
| Wet | 0.42 | 0.39 | 0.37 | 0.36 | 0.29 | 0.24 |
| Snow, summer | 0.13 | 0.11 | 0.09 | 0.01 | 0 | 0 |
| Snow, winter | 0.22 | 0.20 | 0.18 | 0.14 | 0.07 | 0.02 |
| Ice, summer | 0.05 | 0.02 | 0 | 0 | 0 | 0 |
| Ice, winter | 0.14 | 0.14 | 0.09 | 0.05 | 0 | 0 |

Maximum speed through a bend (km/h):

| Case | R = 50 m | R = 100 m | R = 150 m |
|---|---|---|---|
| Dry (summer) | 60 | 80 | 100 |
| Wet | 50 | 60 | 80 |
| Snow, summer / winter | 20 / 30 | 30 / 50 | 40 / 60 |
| Ice, summer / winter | 10 / 30 | 20 / 40 | 20 / 50 |

Two checks against the report. (i) Its "1 g limit gives 97 km/h" is not achievable on dry asphalt with this
tire: the limit at 97 km/h is 0.57 g. (ii) Its "96 to 53 km/h at 0.1 rad" comparison is not reproduced:
at 0.1 rad the Magic Formula car is in drift (beta = -72 deg), so the speed-at-steer metric is not defined
there. The bend-radius table above is the meaningful replacement.

### 3.5 Geography: route-level effect of winter tires
`run_03_geography_routes.m`. Three seeded synthetic routes with a friction-limited speed profile (braking
0.8 mu g, traction 0.3 mu g). These are illustrations, not measured data.

| Route | Summer tires | Winter tires | Result |
|---|---|---|---|
| Nordic rural, winter (64% of distance on snow or ice) | 437.5 s | 344.4 s | winter 21.3% faster |
| Nordic rural, spring (no snow or ice) | 281.8 s | 281.8 s | no difference |
| Mediterranean mountain, dry | 432.6 s | 455.0 s | winter 5.2% slower |
| Atlantic coast, wet | 217.2 s | 217.2 s | no difference |

Concrete example: on the Mediterranean dry route, winter tires cost 22 s, most likely because their lower dry friction (0.80 vs 0.85) limits cornering. The route has no snow or ice, and 74% of its distance is friction-limited. Winter tires should be chosen by
the route's season and surface mix, not by default. Figure: `results/figures/03_nordic_speed_profile.png`.

### 3.6 Tire balance and mass (report: "tire width", "mass distribution")
`run_12_race_car.m`, `run_11_monte_carlo.m`, `run_01`. The report says wider front tires cause instability
and wider rear tires reduce oversteer. In this model, that is a stiffness balance question.

- Race-car balance sweep (total cornering stiffness fixed, mu = 1.3): front share 0.475 gives +0.8 deg/g
  (understeer), 0.500 gives +0.3 deg/g, 0.525 gives -0.1 deg/g with a critical speed of 407 km/h, and 0.550
  gives -0.6 deg/g with a critical speed of 176 km/h. More front stiffness moves the car toward oversteer.
- Road car: a 2% change in front stiffness is enough to flip the sign (the margin is 570 N). Sampling +/-20% on Cf and Cr gives a
  critical speed of 75 km/h when front stiffness is high (see 3.11).
- Mass: a lightweight car (-150 kg) raises the critical speed to 241 km/h; the nose-heavy case
  (+50 kg at 0.5 m) has no critical speed at k = 0.

Decision: tire width is not modelled separately. Its effect is represented by cornering stiffness, which is
the quantity the report's claim depends on.

### 3.7 Active yaw control: PI, PID and LQI (report: "active handling control")
`run_07_yaw_control.m`. Direct-yaw-moment controllers on the nonlinear Magic Formula bicycle with 50 ms
actuator lag. Reference yaw rate is the linear steady gain times a 0.02 rad steer step; a mu-split yaw event (800 N m for
1 s) and a 12 m/s crosswind gust are applied as disturbances. Authority is capped at mu m g track / 4, so the
controller cannot ask for more moment than the tires can use.

| Event | Uncontrolled | PI | PID | LQI |
|---|---|---|---|---|
| Dry, mu-split: rms yaw error (rad/s) | 0.163 | 0.041 | 0.035 | 0.047 |
| Dry, mu-split: peak sideslip (deg) | 34.6 | 12.0 | 12.0 | 12.5 |
| Ice, mu-split: rms yaw error (rad/s) | 0.195 | 0.052 | 0.042 | 0.064 |
| Ice, mu-split: peak sideslip (deg) | 64.7 | 50.8 | 50.5 | 46.8 |
| Dry, crosswind gust: rms yaw error (rad/s) | 0.112 | 0.039 | 0.033 | 0.045 |
| Dry, crosswind gust: peak sideslip (deg) | 21.6 | 11.4 | 11.3 | 11.7 |

Gains: PI Kp = 3637, Ki = 10408; PID Kp = 4731, Ki = 9027, Kd = 182 (filter 0.05 s), tuned with `pidtune` on
the linearised yaw dynamics. LQI uses Bryson weights on [v, r, integral of error, actuator moment].
Concrete example: on ice, yaw control cuts the error by about 4x, but the car still reaches about 50 deg of
sideslip. The yaw controller cannot create friction. The real fix is to limit speed (see 3.10).

### 3.8 State estimation: sideslip and friction (navigation)
`run_08_ekf_friction.m`. An extended Kalman filter with state [v, r, mu]. Measurements: yaw-rate gyro
(0.5 deg/s noise) and lateral accelerometer (0.1 m/s^2 noise); wheel speed and steer known. Truth: dry
(mu 0.85) for 12 s, then ice (mu 0.20). The filter and truth share the same model, which is a perfect-model
test; model mismatch is in the Monte Carlo study (3.11).

Sweep (steer 0.03 rad at 0.4 Hz, 60 km/h):
- Sideslip RMSE after the switch: 0.23 deg (plain EKF), 0.21 deg (gated EKF), 1.77 deg (fixed mu = 0.85).
- Friction at 11 s: 0.84 +/- 0.02 (true 0.85). After the switch the estimate reaches 0.20 within 1.2 s.
- Two-sigma coverage: 99-100% dry, 86-88% on ice.

Straight line (no steering, so no lateral excitation):
- The plain EKF moves to 0.17 at 11 s with two-sigma coverage of 8% in the dry phase. It is confidently
  wrong. The cause: sensitivity of the lateral acceleration to friction is proportional to the estimated
  slip angle (zero at zero lateral speed and growing with it, so the friction information comes from the noise-driven slip estimate). Sensor noise creates a spurious
  slip estimate, and the filter reads that as friction information.
- Two gate designs were tested. Gating on measured lateral acceleration fails on ice, where lateral
  acceleration is small because the car is not turning (86% of ice samples below 0.5 m/s^2), so the filter
  never learns friction. Gating on the model-predicted lateral acceleration fails for the same reason.
- Gating on predicted tire slip (update friction only when either predicted slip angle exceeds 0.01 rad)
  works in both cases: the gated EKF matches the plain filter in the sweep, and in straight-line driving it
  keeps friction at its prior (0.60 +/- 0.31) with 100% dry-phase coverage.

Decision: the friction update is gated on predicted tire slip. This is a design choice, justified by the
failed alternatives above. Figure: `results/figures/08_ekf_sideslip_friction.png`.

### 3.9 Machine learning for friction (offer: ML models)
`run_09_ml_friction.m`. Two learners, hand-coded because the Statistics & ML and Deep Learning toolboxes
are not installed: a 16-unit tanh MLP trained with Adam (cosine learning-rate decay, L2 1e-4) and kernel
ridge regression with an RBF kernel (length scale 2.0 and lambda 0.01, chosen on episodes held out from
training). Inputs: eight features from 2 s windows of speed, steer, yaw rate and lateral acceleration with
sensor noise. Target: friction. Training uses 600 random 8 s episodes (four 2 s windows each, 2400 windows) (friction, speed 30-100 km/h, steer
amplitude 0.01-0.06 rad, frequency 0.2-1 Hz, tire-stiffness scale 0.8-1.2).

| Test set | Constant | Kernel ridge | MLP |
|---|---|---|---|
| In-distribution, RMSE | 0.238 | 0.132 | 0.133 |
| Tire stiffness x0.7 (outside training), RMSE | 0.241 | 0.185 | 0.183 |
| Tire stiffness x0.7, bias | -0.02 | -0.10 | -0.10 |
| Low excitation (steer 0.002-0.008 rad), RMSE | 0.240 | 0.274 | 0.288 |
| Low excitation, bias | +0.01 | -0.07 | +0.15 |

Concrete example: a vehicle that learned friction on dry asphalt and then runs on tires with 30% less
stiffness (a worn or different tire) will read the tires as roughly 0.10 less grippy. The learned model has
no way to tell stiffness from friction, because both scale the lateral force. With low excitation the kernel ridge estimate is biased by -0.07 and the MLP by +0.15, and neither reports its own uncertainty.

Decision: report the uncertainty of the ML estimator alongside its value, and gate it on excitation, the same
way as the EKF. Learned estimators should not run without a confidence signal. (The EKF from 3.8 is the
preferred estimator when a physics model is available.)

### 3.10 Planning and friction-aware MPC (offer: planning and control)
`run_10_dlc_mpc.m`. Approximate double lane change: 3.5 m shift, tanh transitions at 30 m and 80 m
(stylized, not the ISO 3888-2 geometry). Four controllers: pure pursuit (no tire model), nominal MPC
(linear model and friction at mu 0.85), friction-aware MPC (oracle mu), and a friction-aware planner that
stretches the lane change until the peak lateral acceleration fits the envelope min(0.9 mu g, slip-limited
acceleration). The MPC solves a box-constrained quadratic problem with accelerated projected gradient (FISTA)
because `quadprog` is not installed. Constraints: lateral acceleration hinge at 0.9 mu g, sideslip hinge at
8 deg (applied to all MPC variants), steer limit 0.2 rad. The linear model was checked against the nonlinear
truth for small steps: velocity and yaw rate agree to 0.1% on dry and ice.

| Scenario | Pure pursuit | Nominal MPC | Friction-aware MPC | Friction-aware planner |
|---|---|---|---|---|
| Dry, 60 km/h, max error (m) | 2.10 | 0.31 | 0.31 | 0.31 |
| Dry, 80 km/h, max error (m) | 3.88 | 0.53 | 0.53 | 0.43 (path stretched to k = 0.083 /m) |
| Ice, 60 km/h, max error (m) | 5.58 | 6.73 | 4.26 | 1.70 (k = 0.054 /m) |
| Ice, 80 km/h, max error (m) | 4.81 | 4.46 | 3.68 | 2.07 (k = 0.040 /m) |

Concrete examples:
- Dry, 80 km/h: friction awareness changes nothing, because the friction limit is not reached. Friction only
  matters off the dry road.
- Ice, 60 km/h (mu = 0.20): the nominal MPC, which believes mu = 0.85, commands peak lateral acceleration of 0.14 g and overshoots to 6.7 m. The planner holds peak acceleration at 0.10 g, half of mu g, and keeps the error to 1.7 m. Sideslip sits at the 8 deg hinge (8.3 deg planner, 8.4 deg friction-aware MPC).
- Ice, 80 km/h: the planner's envelope is set by the slip limit, about 0.1 g, not by friction (about 0.18 g).
  Sideslip is the binding constraint on ice.

What did not work, and why it is kept in the report:
- A kinematic steer bound delta = a L / u^2 at the friction limit made the nominal MPC saturate on dry
  80 km/h. Near the limit the tires are nonlinear, so this kinematic bound is not a reliable steer limit.
  The bound is reported but not enforced; friction enters only through the lateral-acceleration hinge.
- Without the sideslip hinge, the friction-aware planner on ice reached 31 deg of sideslip.
- An early version of the planner started the stretched reference 0.13 m off the centreline. It now starts on the centreline (X1s = max(30, 3/k_s)).
- Increasing the steer-effort weight from 20 to 100 made ice worse. Solver convergence was checked: 400 and
  2000 iterations give identical results.

Open problem: no ice variant completes the lane change within 1 m. The next step is a robust or tube MPC
with a sideslip margin, or a speed planner (see 6). Figure: `results/figures/10_dlc_mpc.png`.

### 3.11 Robustness: Monte Carlo and tornado (offer: uncertainty)
`run_11_monte_carlo.m`. 120 joint draws of mass (+/-5%), Cf and Cr (+/-20% each), CG position (+/-0.10 m, L
fixed), dry friction (+/-10%), ice friction (+/-20%), side-force slope (+/-25%), centre of pressure
(+/-0.10 m). Iz scales with mass.

- Critical speed: 62 of 120 draws understeer (no critical speed). Of the 58 oversteering draws, the 5th and 95th percentile are 55 and 211 km/h (mean 107 km/h). 36 of 58 (62%) have a critical speed below 100
  km/h.
- Dry, 80 km/h lateral acceleration limit: mean 0.54 g (5th-95th percentile 0.24-0.68 g); 18 draws have no
  steady solution.
- Ice, 60 km/h lateral acceleration limit: mean 0.13 g (0.04-0.17 g); 36 draws have no steady solution.
- Crosswind drift at 10 s (9 m/s, linear tires, sustained wind): mean -34 m, 5th-95th percentile
  -104 m to -1 m. This is not comparable with section 3.1: that study used a 1.5 s gust and the Magic
  Formula tire. The linear tire cannot saturate, so this drift can overstate the real value; it is used for sensitivity only.

Tornado on the ice limit (one parameter at a time): front stiffness Cf (+/-20%) and rear stiffness Cr have
the largest effect on balance, which determines whether the car understeers at all; ice friction (+/-20%)
moves the limit from 0.07 to 0.14 g; CG position moves the critical speed between 75 km/h and infinity.
Mass and side-force slope leave the ice limit unchanged at 0.01 g resolution. Figure:
`results/figures/11_monte_carlo.png`.

Concrete example: the report's car is 2% from changing sign. A 20% stiffness error at the front axle, which
is well within the range of tire-to-tire and load-to-load variation, moves the critical speed to 75 km/h.
The report's stable-at-228 km/h conclusion should be read as nominal only.

### 3.12 Motorsport (report: "motorsport engineering")
`run_12_race_car.m`. A 1000 kg car with 60 kN/rad front and 66 kN/rad rear stiffness, mu 1.3 [all assumed].

| Car | Mass (kg) | Front share | Understeer (deg/g) | Critical speed | ay limit at 100 km/h (g) |
|---|---|---|---|---|---|
| Road car (report) | 1400 | 54% | -0.33 (oversteer) | 228 km/h | 0.58 |
| Race car (assumed) | 1000 | 48% | +0.77 (understeer) | none | 1.18 |

The race car's balance sweep is in 3.6. Steer needed at 150 km/h, linear theory: 1.6 deg at 1.0 g, 2.1 deg at
1.3 g. Figure: `results/figures/12_race_car.png`.

### 3.13 Integrators and stiff dynamics (report: "numerical approximations")
`run_06_numerics_stiff.m`. Linear model with a steering actuator lag (time constant tau), solved exactly with
the matrix exponential and with Euler, RK4 and backward Euler.

- tau = 50 ms (eigenvalue -20): all methods stable; RK4 error about 1e-9 at dt = 0.01 s.
- tau = 10 ms (eigenvalue -100, stiffness ratio 112): Euler stable only for dt < 0.020 s and unstable at 0.025 s; RK4 stable for dt < 0.0278 s (error 3.4e-8 at 0.025, unstable at 0.03); backward
  Euler stable at every dt tested, first order (error 4e-3 at 0.025).

Decision: the simulations use RK4 at dt = 0.005 s and the EKF predicts with RK4 at dt = 0.01 s; both are well inside the RK4 stability limit for the
50 ms actuator and the 10 ms case. Backward Euler is the choice when the actuator is much faster than the
step size.

## 4. Decisions justified by real-world conditions

| Decision | Real-world condition | Evidence |
|---|---|---|
| Friction-limited yaw-moment authority | Tires cannot produce more moment than mu F_z allows | 3.7: uncapped moment is not realisable on ice |
| Friction gate on EKF update | Low-friction surfaces produce small lateral acceleration, and straight driving gives no friction information | 3.8 |
| Sideslip hinge in MPC | Stability is lost before the friction limit on low-friction roads | 3.10: ice limit is set by slip, not friction |
| Speed-dependent look-ahead for pure pursuit | Longer look-ahead at higher speed | 3.10 |
| Lane change stretched on ice | Real planners lengthen manoeuvres on low-friction roads | 3.10: planner error 1.7 m vs 6.7 m |
| Winter tires chosen per route | Winter tires cost about 22 s on a dry mountain route but save 21% on a snow-and-ice route | 3.5 |
| Passenger effect reported at k = 0, 0.8, 1 | Real tire load sensitivity is unknown | 3.2 |
| Race car with mu 1.3 | Slick tires on dry asphalt, race-track conditions | 3.12 [assumed] |

## 5. Limitations

- The tire model is Magic Formula with [assumed] coefficients and a fixed reference load. Its load
  sensitivity is the main unknown behind the passenger and balance results.
- The EKF is tested with a perfect model. Model mismatch is sampled in the Monte Carlo study, not tested
  inside the filter.
- The MPC uses an oracle friction value; the EKF is not yet connected to it (planned as an optional capstone).
- The lane change is a stylized path, not the ISO 3888-2 geometry.
- No measured data was used. Every route, friction table entry, aerodynamic coefficient and race-car
  parameter is an assumption and should be replaced when data exists.
- Literature leads in `REFERENCES.md` have not been checked against their full text.

## 6. Next steps (not done)

- Speed planning: add a longitudinal model so the planner can slow down instead of stretching the path.
- Robust or tube MPC with a sideslip margin, to close the ice gap in 3.10.
- Connect the EKF friction estimate to the MPC and DYC controllers (closed-loop estimation and control).
- Active suspension and tire temperature are named but not modelled; no data.
- Reinforcement learning controller: possible, but it needs many episodes and gives no friction guarantee.
