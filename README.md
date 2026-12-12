# Drone Propulsion Sizing and Flight Simulation (AE 352 Team 27 Final Project, Fall 2026)

This repository has two parts: a **6-DOF flight simulation** of the quadcopter
(`ae_352_final_project_V5.ipynb`) and a **propulsion and battery sizing** model
(`FlightTimeModel.py` and its notebooks). The simulation shows that the vehicle
can fly the three performance goals; the sizing model checks the energy and power
the flights need.

Steady-state propulsion and battery sizing tools for the quadcopter digital-twin
project. Given a vehicle mass and a mission profile (a list of thrust-to-weight
ratios held for set durations), the model computes the propeller RPM, motor and
ESC operating point, and battery charge/energy drawn, and checks whether the
mission fits within the usable battery capacity (ER3: achieve the performance
goals without exhausting the power supply).

## Repository contents

| File | Purpose |
|---|---|
| `ae_352_final_project_V5.ipynb` | Rigid-body flight simulation of the quadcopter for the three performance goals (hover, circle, waypoint mission with landing). See [Part 2](#part-2-flight-dynamics-simulation). |
| `FlightTimeModel.py` | Core model: the `Drone` class (propeller, motor, ESC, and battery chain). |
| `FlightTimeModel_runcase.ipynb` | Runs the mission for one fixed vehicle (MTOW 1.839 kg and TOW 0.85578 kg) and prints a per-segment table. |
| `WeightSweep.ipynb` | Sweeps vehicle weight, finds the maximum weight that completes the mission on the usable battery capacity, and plots mission charge vs. weight. |
| `requirements.txt` | Python dependencies. |

## Setup

Requires **Python 3.12 or newer** (`WeightSweep.ipynb` uses f-strings that reuse
the same quote character inside the braces, which older versions reject).

```bash
python -m venv .venv
source .venv/bin/activate        # Windows: .venv\Scripts\activate
pip install -r requirements.txt
jupyter notebook
```

Open any notebook and run all cells. The two sizing notebooks import `FlightTimeModel`, so launch
Jupyter from the repository root. `ae_352_final_project_V5.ipynb` is self-contained.

`WeightSweep.ipynb` saves `weight_sweep.png` in the working directory.

## Part 1: Propulsion sizing

### Baseline configuration

| Item | Value |
|---|---|
| Motor | Hacker A20-50 S Evo, KV 1088 rpm/V, I0 = 0.4 A, R = 0.232 ohm |
| ESC resistance | 0.015 ohm |
| Battery | 3S, 3.7 V/cell (constant), 2.2 Ah, 0.005 ohm/cell |
| Usable capacity | 80% of rated (20% reserve) |
| Propeller | APC 9x6 SF, static (J = 0) CT and CP tables vs. RPM |
| Air density | 1.225 kg/m^3 (ISA sea level) |
| Motors | 4 |

### How the model works

For a requested thrust-to-weight ratio (TWR), each operating point is solved as follows:

1. **Thrust to RPM.** Thrust per motor is `TWR * m * g / n_motors`. Since `T = CT(RPM) * rho * n^2 * D^4` and CT depends on RPM, RPM is found with a root finder (`brentq`). CT and CP are linearly interpolated from the APC static-thrust table.
2. **Shaft power and torque.** `P = CP * rho * n^3 * D^5`, `Q = P / (2 pi n)`.
3. **Motor electrical state.** `I_motor = Q / Kq + I0` with `Kq = 60 / (2 pi KV)`, and `V_motor = I_motor * R_motor + RPM / KV`.
4. **ESC duty cycle.** Solves `V_motor = d * V_pack - d^2 * I_motor * R_eff`, where `R_eff = n_motors * R_pack + R_esc`, for the throttle `d`. The point is rejected (`ValueError`) if the battery cannot supply it (voltage sag) or `d > 1`.
5. **Battery side.** Battery current is `n_motors * d * I_motor`; bus voltage is `V_pack - I_batt * R_pack`; power is `V_bus * I_batt`.

Segments are integrated at constant current for their duration to give charge (Ah)
and energy (Wh). A flag is printed when the required RPM falls outside the
propeller data table (values then clamp to the table ends).

#### Key API

```python
from FlightTimeModel import Drone

drone = Drone(weight_kg=0.85578)          # total vehicle mass (TOW) OR 1.384 kg for MTOW
drone.operating_point(twr=1.0)            # dict of RPM, throttle, currents, power
drone.segment(twr=1.0, duration_s=60)     # operating point + charge/energy used
drone.run_profile(mission)                # mission = [(label, twr, seconds), ...]
drone.endurance_s(1.0)                    # prints hover endurance on usable capacity
```

### Mission profile used

Derived from the project performance goals (hover 2 min, 1 min circle, 5 m legs
with a 90 degree yaw, slow landing):

| Segment | TWR | Duration (s) |
|---|---|---|
| takeoff/climb | 1.02 | 5 |
| hover 2 min | 1.00 | 120 |
| circle 1 min | 1.00 | 60 |
| accel leg 1 | 1.02 | 3 |
| cruise leg 1 | 1.00 | 5 |
| hover 1 | 1.00 | 2 |
| yaw 0-90 deg | 1.00 | 2 |
| cruise leg 2 | 1.00 | 5 |
| hover 2 | 1.00 | 8 |
| landing | 1.00 | 150 |

### Results (as saved in the notebooks)

- At MTOW **1.384 kg** the 360 s mission uses **1.758 Ah**, about 80% of the 2.2 Ah pack, which is right at the usable limit.
- Chosen TOW is **0.85578 kg**, which uses **0.809 Ah**, about 37% of the 2.2 Ah pack.
- Hover current is about 8.10 A at about 3910 RPM and 42.8% throttle; hover endurance on usable capacity is about 13.0 min.
- Peak per-arm currents at that weight: 4.83 A (ESC to motor), 2.10 A (battery to ESC).
- In the sweep, weights of about 2.8 kg and above are not flyable (throttle would exceed 100%).

## Part 2: Flight dynamics simulation

`ae_352_final_project_V5.ipynb` simulates the quadcopter's 12-state rigid-body
motion and drives it through the three performance goals. Run the cells in
order: `drone_dynamics` is defined twice (an open-loop version for goal 1 and a
controlled version for goal 2), and goal 3 uses its own `drone_dynamics_q3`.

### What it does

1. **Vehicle parameters.** Takes the take-off mass (0.85578 kg, with 0.029 kg per
   motor) and models the airframe as a rectangular box plus four motor boxes on
   450 mm arms. The center of mass and the moments of inertia (`Ixx`, `Iyy`,
   `Izz`) come from the box formulas and the parallel-axis theorem. The
   thrust coefficient is `kf = rho * Ct * D^4 / (4 pi^2)` with `Ct = 0.145` and a
   9 in (0.2286 m) propeller. `km` is the rotor yaw-torque coefficient.
2. **Equations of motion.** The state is `[x, y, z, vx, vy, vz, phi, theta, psi,
   phidot, thetadot, psidot]`. Each rotor produces thrust `kf * Omega^2`;
   translational acceleration comes from total thrust tilted by roll, pitch, and
   yaw; angular acceleration comes from the rotor torque differences and the
   gyroscopic cross terms.
3. **Performance goal 1: hover.** Constant hover rotor speed
   `Omega_hover = sqrt(m g / (4 kf))` on all four rotors, open loop, starting at
   z = 1 m for 120 s.
4. **Performance goal 2: circle.** A circular path of radius 2 m at 0.5 m/s and
   constant 1 m altitude for 60 s. A PD position controller (`Kp = Kd = 1`)
   commands accelerations, which are turned into a thrust and desired roll and
   pitch. A PD attitude loop then produces body torques, and a rotor mixer
   (`rotor_mixer`) inverts the thrust/torque allocation matrix `B` to get rotor
   speeds.
5. **Performance goal 3: waypoint mission and landing.** A scripted trajectory
   (smooth cubic profiles for the moves) is tracked with position gains
   `Kp = Kd = 2` and attitude gains `Kp = 50`, `Kd = 10`:

   | Phase | Duration (s) |
   |---|---|
   | Take off to 1 m | 5 |
   | Hover | 5 |
   | Move 5 m along x | 5 |
   | Hover | 2 |
   | Yaw 90 degrees left | 2 |
   | Move 5 m along y | 5 |
   | Hover | 8 |
   | Vertical landing from 1 m | 130 |

   The integration stops early with a terminal event when the vehicle reaches
   z = 0.
6. **Integration.** All three runs use SciPy `solve_ivp` with the default
   **RK45** method (adaptive step size, `rtol = 1e-3`, `atol = 1e-6`). There is no
   fixed timestep. Goal 3 limits the step with `max_step = 0.05` s, and results
   are saved on a uniform `t_eval` grid (1000 points for goals 1 and 2, 2000 for
   goal 3).

### What it returns

| Output | Description |
|---|---|
| `sol_q1`, `sol_q2`, `sol_q3` | `solve_ivp` result objects. `.t` is time and `.y` is the 12 x N state history. |
| Position and attitude plots | For each goal: x, y, z vs. time and roll, pitch, yaw (degrees) vs. time. |
| `O_q1`, `O_q2`, `O_q3` | 4 x N arrays of rotor angular speed (rad/s) from `extract_rotor_speeds(sol, 'q1' \| 'q2' \| 'q3')`. |
| Rotor speed plots | `plot_individual_rotors` draws one subplot per rotor. |
| Printed inertias | `Ixx`, `Iyy`, `Izz` (kg m^2) about the center of mass. |
| Printed landing speed | Maximum vertical speed during the landing phase of goal 3. |
| Printed peak rotor speeds | Maximum speed of each rotor in each goal, for comparison against the motor and propeller limits. |
| 3D flight path | One plot with the hover point and the goal 2 and goal 3 trajectories. |

The final cell defines `rad_to_rpm` and the rotor disk area `A_disk` for
converting rotor speeds and checking power, but the notebook does not compute
electrical power or energy. Use `FlightTimeModel.py` for that.

### Notes on the simulation

- The sizing model and the simulation share the same take-off mass and propeller
  size, so the hover rotor speed from the simulation (about 3910 RPM) matches the
  sizing result.
- Rotor speed commands are clipped at zero in the mixer but are not limited by
  the motor's maximum speed or by battery voltage. Check the printed peak speeds
  against the limits.
- Aerodynamic drag and forward-flight propeller effects are not modeled.

## Limitations and notes (propulsion sizing)

- Segments are **quasi-steady** (constant TWR). The model sizes propulsion and energy; it does not simulate the 6-DOF rigid-body dynamics, drag, or forward-flight propeller effects (static J = 0 data only).
- Battery cell voltage is constant, so there is no discharge-curve model.
- Control-lag and motor transients are ignored.
- Prop data tables cover roughly 2397 to 6540 RPM.
