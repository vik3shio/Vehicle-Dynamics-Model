# References and literature leads

Status key:
- **Textbook**: standard reference. Not opened in this session; cited from general knowledge, check the edition.
- **Standard**: named test standard. Not opened; confirm the current edition before citing.
- **Lead**: found by web search. Title, authors and year come from search snippets, not from reading the full text.
  Read the source and check every claim before citing it in submitted work.

## Textbooks
- Pacejka, H. B. *Tire and Vehicle Dynamics*, Butterworth-Heinemann. Magic Formula; friction scaling. **Textbook**
- Gillespie, T. D. *Fundamentals of Vehicle Dynamics*, SAE, 1992. Bicycle model, understeer gradient. **Textbook**
- Milliken, W. F. and Milliken, D. L. *Race Car Vehicle Dynamics*, SAE, 1995. Balance, race-car setup. **Textbook**
- Rajamani, R. *Vehicle Dynamics and Control*, Springer. Yaw control, estimation. **Textbook**

## Standards
- ISO 3888-2: double lane change test. The path in `run_10` is a stylized approximation of it. **Standard**
- ISO 8349: named in the lead list; scope not checked. Relevant to the friction table in `run_02`. **Standard** (confirm scope)
- ASTM E1859: named in the lead list; scope not checked. **Standard** (confirm scope)

## Literature leads by topic

### Tire modelling and friction scaling (`run_00`, `run_02`, `run_11`)
- arXiv:2305.18422. Tire-model scaling with friction. **Lead**
- Braghin, F. et al. (2006). Author and year from a snippet; title not checked. **Lead**

### State and friction estimation (`run_08`)
- Grip, H. F. et al. (Washington State University / JPL). Sideslip and friction estimation with an EKF; ACC 2009 and CSM 2009 conference versions. **Lead**
- PubMed Central PMC10821337. Adaptive unscented Kalman filter for vehicle state estimation. **Lead**

### Machine learning for tires and friction (`run_09`)
- arXiv:1908.00452. Time-delay neural network tire model (details not checked). **Lead**
- PLOS ONE, PMC5298280. Unscented Kalman filter with a generalized regression neural network. **Lead**
- Acosta, M. and Kanarachos, S. Neural-network tire model inside an EKF. Names from a snippet; verify. **Lead**
- arXiv:2302.03560. Title and topic not checked. **Lead**
- IEEE Access, 2023. DOAJ record 296eecadb0a0423cb2e851b9542a993f; title and authors not checked. **Lead**

### Direct yaw-moment control, PI/PID/LQI (`run_07`)
- Lenzo, B. Single-input single-output direct yaw-rate control. Sheffield Hallam University repository (shura.shu.ac.uk). **Lead**
- arXiv:2304.11796. Adaptive MPC with direct yaw control. **Lead**
- Chinese Journal of Mechanical Engineering, 2016 (cjme.springeropen.com). Yaw-moment control. Title not checked. **Lead**

### Planning and MPC for lane change (`run_10`)
- MathWorks documentation: Vehicle Dynamics Blockset, double lane change example (vdynblks). **Lead** (documentation, not a paper)
- TU Delft, SAE 2023-01-0645. Title and topic not checked. **Lead**
- core.ac.uk: hierarchical nonlinear MPC (topic and results not checked). **Lead**
- arXiv:2308.06742. Model predictive contouring control (MPCC). **Lead**

### Aerodynamics and crosswind (`run_04`, `run_11`)
- arXiv:2408.11969. DrivAerML: high-fidelity CFD dataset of car bodies. **Lead**
- Chalmers University thesis on the trade-off between CG position and centre of pressure. Title not recorded. **Lead**
- NASA JPL, 1979. Wind-tunnel report, NTRS 19790020936. **Lead**

### Roll dynamics and load transfer (`run_05`)
- Hamblin et al. (Penn State), 2006. Low-order roll dynamics. Author list not checked. **Lead**
- Cameron, 2005. Master's thesis on roll dynamics. **Lead**
- Lapapong, 2011. Roll dynamics. **Lead**

## Parameters marked [assumed] in the code
Friction table compound split, aerodynamic coefficients, Magic Formula coefficients C = 1.30 and E = 0.97,
roll stiffness and damping, race-car parameters, actuator lag: these are typical values chosen for the
study, not values taken from a specific source. Replace them with measured data where it exists.
