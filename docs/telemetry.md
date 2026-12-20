# Basic Flight Data Records

position, velocity, acceleration, motor speeds, force, torque, and position error are all recorded. After each simulation run, the following files are saved automatically under `runs/<MMDD-HHMM>_<experiment>_<backend>[_video]/`:

- `basic.csv` contains one row per completed physics step by default. Column names include the component and unit.
- `telemetry.jsonl`: keeps the full pre-step/post-step states, control inputs, actual actuator states, and the basic data. It also records the synthesized sensor readings `sensors` and the state estimation `estimation` for each step (see "Sensor readings and state estimation").
- `telemetry_schema.json`: the mapping between CSV columns and JSON fields, with units, reference frames, sampling times, and source descriptions.
- `config.json` / `metadata.json`: the actual config (with `extends` and `--set` already expanded), backend description, USD layer hashes (isaaclab), vehicle properties, model limits, the mission phase schedule `mission_phases`, the git commit, and the command-line `provenance`.
- `metrics.json`: overall and per-phase metrics computed from `telemetry.jsonl` (`isaac_drone/f_data/evaluation/metrics.py`), shared by `summarize`, `compare`, and `sweep`.
- `README.md`: the run card, generated from the files above (`isaac_drone/f_data/evaluation/catalog.py`). It contains the command line, code version, full physics settings, videos, results, per-phase metrics, and all plots. `python -m isaac_drone runs` lists all runs using the same information.

## Path phases and cruise-only data

`mission_phase` identifies the interval start in the coarse schedule. The path phase is nested under `line`, `circle`, `square`, `figure_eight` or `helix`. The same `trajectory_phase` appears at the JSONL root, in `basic`, and in both CSV files. Its value is `accelerate`, `cruise` or `decelerate` only when the entire interval from the held reference timestamp through the physics endpoint fits inside that piece of the reference law. The value is blank elsewhere. A tracking error never removes a row. See `metadata.json` for the absolute `trajectory_intervals` triples (name, start, end).

`cruise.csv` is created on the first qualifying step and retains every such step regardless of preview stride. A run without cruise samples has no cruise file or cruise metrics. Check the final run status before comparing partial logs. `metrics.json` contains the whole path and each nested phase. Do not add these overlapping groups. Compare runs with `python -m isaac_drone compare runs/A runs/B --phase cruise`. The plots align on the first selected interval while raw clocks stay absolute.

HDF5 exports provide zero-based `accelerate_rows`, `cruise_rows` and `decelerate_rows` for the phases present. These index the full physics series. For delayed sensor comparisons, check acquisition timestamps separately. Legacy logs without path labels do not produce these indices.

## Version6 sampling and export

- `pre_step_state` and `post_step_state` are the true states at the ends of each physics interval. `state` is the feedback available to the controller. Use the two truth fields, applied motor signals and disturbances to train a dynamics model.
- Filter on `control_updated` when learning a controller. The other rows hold the previous command. `compute_time_ms` is only present as a number on updates. `controller.position_control` and `controller.attitude_control` store the internal signals of the cascaded controller.
- Sensor samples are asynchronous. Use their own timestamps. A missing sample and a measured zero have distinct meanings.
- Run `python export.py RUN_DIR` to create `signals.h5` on demand. Numeric JSON paths become HDF5 paths. The leading axis counts physics steps, missing samples are NaN, and `control_rows` contains zero-based row indices. The `info` group carries JSON metadata. Text labels and event details remain in the raw JSONL. Existing exports are never overwritten.

## Basic fields

The fields below are in the `basic` object of each JSON record. The CSV expands vectors into components; see `telemetry_schema.json` for the exact column names.

| Requirement | JSON field | Unit and meaning |
|---|---|---|
| Position | `position_w_m` | Position of the vehicle center of mass in the world frame, m |
| Velocity | `velocity_w_m_s` | Velocity of the vehicle center of mass in the world frame, m/s |
| Acceleration | `acceleration_w_m_s2` | World-frame average motion acceleration over the current physics step, m/s² |
| Solver acceleration | `acceleration_native_w_m_s2` | Mass-weighted value of the PhysX center-of-mass accelerations of the rigid bodies, recorded when available, m/s² |
| Motor speeds | `motor_speed_rps` / `motor_speed_rpm` / `motor_speed_rad_s` | Speed magnitudes of the four rotors: rps, rpm, rad/s |
| Force | `force_command_b_n` / `force_motor_b_n` / `force_submitted_b_n` / `force_net_w_n` | Control demand, force produced by the motors, force submitted to the physics engine, and total net force derived from motion, in N |
| Torque | `torque_command_b_nm` / `torque_motor_b_nm` / `torque_submitted_b_nm` / `torque_net_w_nm` | Torque about the vehicle center of mass at the same stages as above, in N·m |
| Position error | `position_error_w_m` / `position_error_norm_m` | Three-axis position error, target minus actual, and the three-dimensional Euclidean distance, m |

The target position/velocity/acceleration, quaternion, angular velocity/angular acceleration, allocated force/torque, disturbance force/torque, and the commanded and actual thrust of each rotor are saved as well.

## Ideal value, actual value, and error

Every tracked quantity is recorded as an ideal value, an actual value, and an error. The error is always **ideal value − actual value**, in the same reference frame and unit as the pair it belongs to. The norm columns give the three-dimensional size of the error.

| Quantity | Ideal value | Actual value | Error |
|---|---|---|---|
| Position | `target_position_w_m` (trajectory target) | `position_w_m` | `position_error_w_m`, `position_error_norm_m` |
| Velocity | `target_velocity_w_m_s` | `velocity_w_m_s` | `velocity_error_w_m_s`, `velocity_error_norm_m_s` |
| Acceleration | `target_acceleration_w_m_s2` | `acceleration_w_m_s2` (velocity difference) | `acceleration_error_w_m_s2`, `acceleration_error_norm_m_s2` |
| Attitude | `target_quaternion_wxyz`, `target_attitude_rpy_rad` (desired attitude R_d from the controller) | `quaternion_wxyz`, `attitude_rpy_rad` | `attitude_error_rpy_rad` (per-angle difference, wrapped to ±π), `attitude_error_angle_rad` (single rotation angle from actual to desired) |
| Angular velocity | `target_angular_velocity_b_rad_s` (desired angular velocity from the controller, rotated into the actual body frame) | `angular_velocity_b_rad_s` | `angular_velocity_error_b_rad_s`, `angular_velocity_error_norm_rad_s` |
| Motor speed | `motor_speed_command_rps` / `_rpm` (limited speed command) | `motor_speed_rps` / `_rpm` | `motor_speed_error_rps` / `_rpm` |
| Rotor thrust | `motor_thrust_command_n` | `motor_thrust_applied_n` | `motor_thrust_error_n` |
| Force | `force_command_b_n` (control demand) | `force_motor_b_n` (motor output) | `force_error_b_n`, `force_error_norm_n` |
| Torque | `torque_command_b_nm` | `torque_motor_b_nm` | `torque_error_b_nm`, `torque_error_norm_nm` |

Notes:

- Attitude is written as Z-Y-X Euler angles (roll, pitch, yaw) so that it is easy to read, and the quaternion is still the unambiguous original record. The per-angle error is not a rotation vector; to judge the size of the attitude error, use `attitude_error_angle_rad`.
- Force and torque tracking errors include allocation saturation, launch scaling and any model mismatch.
- The net force derived from motion, `force_net_w_n`, is a result. Its ideal value is mass × target acceleration, and its error equals mass × acceleration error, so it is not recorded a second time.
- The target stays the same within a control period (by default physics runs at 200 Hz and control at 100 Hz), while the actual value changes at every physics step. So the error shows a small sawtooth between neighboring steps. This comes from holding the target and is not a recording error.
- When there is no source for the ideal value (for example, old logs or a custom backend), the corresponding ideal-value and error columns are left empty instead of being filled with 0.

## Wind and disturbances

Disabled environment channels are blank. Read columns by name when comparing older runs.

| Field | Meaning |
|---|---|
| `wind_w_m_s` / `wind_mean_w_m_s` / `wind_turbulence_w_m_s` / `wind_speed_m_s` | World-frame wind velocity at the center of mass, its deterministic part (mean + gradient + gusts), its OU turbulence part, and the wind speed; 0 outside the wind field time window |
| `force_wind_drag_b_n` | Airframe force in body axes, also recorded as the disturbance force |
| `torque_wind_drag_b_nm` | Moment about the CoM in body axes, also recorded as the disturbance moment |

These two fields describe the same physical load as the disturbance fields. Do not add them again.

## Sensor readings and state estimation (JSONL)

Each step record has two more top-level fields. They are written only to `telemetry.jsonl` and not to `basic.csv` (the basic CSV still keeps only the motion and dynamics data). For the configuration, see the "Sensors and state estimation" section of docs/configuration.md; for the models and formulas, see Section 5 of docs/architecture.md.

### `sensors`

When `sensors.enabled: false`, this field is `null`. Otherwise it contains four keys, `imu`, `magnetometer`, `barometer`, and `gps`, and each key is `null` when no reading is published in this step. The readings are synthesized from the simulation ground truth at the start/end of this step. The same noisy sensor model runs in both feedback modes. In truth mode readings are logged independently. In closed loop each released measurement is passed to the estimator before the next control step.

| Sensor | Reading fields | Ground truth recorded with it |
|---|---|---|
| `imu` (200 Hz by default) | `accelerometer_m_s2` (specific force in the sensor frame, about (0, 0, +9.81) at rest), `gyroscope_rad_s` (body angular velocity at the end of the step) | `true_specific_force_s_m_s2`, `true_angular_velocity_s_rad_s` |
| `magnetometer` (50 Hz) | `magnetic_field_ut` (sensor frame, µT) | `true_magnetic_field_s_ut` (geomagnetic field + motor interference), `motor_interference_s_ut` |
| `barometer` (50 Hz) | `altitude_m` (world z of the mounting point) | `true_altitude_m` |
| `gps` (10 Hz, 0.12 s delay) | `position_w_m`, `velocity_w_m_s` (local ENU position/velocity of the antenna, not latitude and longitude) | `true_position_w_m`, `true_velocity_w_m_s` |

Each reading has its own `time_s`, which is the time the reading describes, that is, the end of the step in which it was sampled. A sensor with delay (only GPS by default) appears in the record `delay_s/dt` steps after sampling. At that point the reading's `time_s` is one delay earlier than the record's `post_step_state.time_s`, so plots and estimators should both use the reading's own `time_s`. The `true_*` fields are noise-free ideal values used to draw the "reading vs ground truth" plots and to compute the sensor error. The estimator update excludes those fields and the simulated motor interference diagnostic.

### `estimation`

When `estimation.mode: truth` and no state provider is injected, this field is `null`. Otherwise it contains the following fields:

| Field | Meaning |
|---|---|
| `kind` / `mode` / `used_by_controller` | Estimator type (`passthrough` appears only in tests and older logs), mode (`closed_loop` or `injected` for an injected provider), and whether the controller used this state |
| `state` | Estimated state at the end of the step (`time_s`, `position_w`, `quaternion_wxyz`, `linear_velocity_w`, `angular_velocity_b`), at the same time as `post_step_state` |
| `error` | **Estimation error = ground truth − estimate**: `position_w_m`, `velocity_w_m_s`, `angular_velocity_b_rad_s` and their norms; the attitude error is split into the rotation vector `attitude_error_rad` (Log(R_estᵀ R_true)), its angle `attitude_error_angle_rad`, the tilt error `tilt_error_rad` (the angle between the two body Z axes), and the yaw error `yaw_error_rad` |
| `control_error` | **Control error = reference − estimate**: `position_w_m`, `velocity_w_m_s` and their norms; the reference is the target held in this step |
| `covariance_diag` / `nis` | Current posterior variances in XYZ blocks (position, velocity, local attitude, gyro bias, accel bias) and normalized innovation squared per newly released aiding sensor |
| `accepted` / `acquisition_time_s` | ESKF gate decisions and sample timestamps at release. Later replay does not rewrite earlier log records. |
| `replayed_steps` | Steps from earliest new sample to current time, normally 24 on GPS delivery and 0 otherwise |
| `gyro_bias_b_rad_s` / `accel_bias_b_m_s2` | Estimated body-axis biases. See [ESKF](eskf.md) for the update equations. |

The three errors are related as follows: `basic.position_error_w_m` is the **total error = reference − ground truth**, so

$$
\text{total error} = \text{control error} - \text{estimation error}
$$

`metrics.json` gives, for each phase, `estimation_position_error_rms_m` / `_max_m`, `estimation_velocity_error_rms_m_s`, `estimation_tilt_error_rms_deg`, `estimation_yaw_error_rms_deg`, `estimation_angular_velocity_error_rms_rad_s`, and `control_position_error_rms_m`; they are `null` when there is no estimation record. `summarize` adds one summary line for the estimation error after the table, and the metrics table of the run card has these extra rows only when there is an estimation record. The top-level `state_source` says which state the controller used: `simulation_truth`, `estimate:<kind>`, or `injected_state_provider`.

## Plots

Flights and batches do not generate figures by default. Use `--figures` to opt in, or create plots later from a recorded run in its `plots/` directory.

```bash
python -m isaac_drone plot                  # the latest run
python -m isaac_drone plot runs/<run directory>   # a specific run
```

| File | Content |
|---|---|
| `trajectory_3d.png` | Three-dimensional trajectory of the center of mass and top view, actual vs target |
| `position.png` / `velocity.png` / `acceleration.png` | Three axes, actual vs target; the last row shows the error and the error norm (the legend gives the maximum and RMS); the acceleration plot also shows the PhysX solver value |
| `attitude.png` / `angular_velocity.png` | Roll/pitch/yaw (deg) and body angular velocity (deg/s), actual vs desired; the last row shows the error |
| `motor_speed.png` / `rotor_thrust.png` | Speeds of the four motors (rpm) and thrust of each rotor, actual vs commanded; the last row shows the error; when wind acts on the rotors, the speed plot also shows the equivalent rotor speed |
| `force.png` / `torque.png` | Body-frame force/torque, motor output vs control demand; the last row shows the error |
| `wind.png` | Three axes of the world-frame wind velocity at the center of mass: actual wind velocity vs mean + gusts; the last row shows the OU turbulence part and its norm (maximum, RMS). Drawn only for runs with the wind field enabled |
| `wind_drag.png` | Airframe drag force in body axes |
| `wind_torque.png` | Aerodynamic moment about the CoM in body axes |
| `sensors_accelerometer.png` / `sensors_gyroscope.png` | IMU readings vs true specific force / true angular velocity (sensor frame); the last row shows ground truth − reading. The horizontal axis is the reading's own time; drawn only for runs with sensors enabled |
| `sensors_magnetometer.png` / `sensors_barometer.png` | Magnetometer reading vs true magnetic field (geomagnetic field + motor interference); barometric altitude vs true altitude of the mounting point |
| `sensors_gps_position.png` / `sensors_gps_velocity.png` | GPS antenna position/velocity readings vs ground truth (local ENU), aligned by reading time, so the delay does not show on the horizontal axis |
| `estimation_position.png` / `estimation_velocity.png` / `estimation_attitude.png` / `estimation_angular_velocity.png` | Estimate vs ground truth; the last row shows the estimation error (ground truth − estimate); in the attitude plot the error norm is the rotation angle. Drawn for runs containing recorded state estimates |

The vertical dashed lines in the plots are the boundaries between mission phases (taken from `mission_phases` in `metadata.json`, for example spin_up / takeoff / helix / hold; old run directories use the earlier delay / takeoff / helix / hold boundaries). Error columns missing from old logs are computed as "ideal − actual" when plotting, and for quantities without an ideal value only the actual value is drawn.

## Time alignment

Each `basic` record has four time fields:

- `step_start_time_s`: the start time of this physics step.
- `sample_time_s`: the end time of this physics step; the actual position, attitude, and velocity are taken at this time.
- `interval_dt_s`: the difference between the two, which is the physics step length actually used.
- `reference_sample_time_s`: the time at which the target used in this step was last sampled by the control loop.

The control rate can be lower than the physics simulation rate. For example, with the default 200 Hz physics and 100 Hz control, the second physics step keeps using the control target sampled in the first physics step. The recorded error is defined as:

```text
position_error_w_m = target position held in this physics step - actual center-of-mass position after the physics step ends
position_error_norm_m = sqrt(error_x² + error_y² + error_z²)
```

An error defined this way reflects the target that was actually used. The trajectory generator is not called again to produce a future target that was never passed to the controller. If a future helix task also needs "the error of the continuous analytic trajectory at the current time", that reference should be added as a separate quantity so that the two definitions stay apart.

To stay compatible with the original logs, the top-level JSON `time_s` still means the start of the step, `state` is still the start-of-step state used for control, and `post_step_state` is the simulation ground truth at the end of the step. When plotting `basic` data, use its own `sample_time_s`.

## Where the acceleration comes from

The acceleration in the main record is computed at every physics step with the formula below:

```text
acceleration_w = (velocity_w_end - velocity_w_start) / interval_dt
```

The calculation uses the actual simulated center-of-mass velocity at both ends of this step. It does not use the target acceleration, the estimator output, or the velocity last written to the file. So even if the log downsampling rate changes, the acceleration still uses the correct time interval. The first record after a reset uses the reset state and the state at the end of the first physics step, so no extra zero has to be added.

This is the **interval-averaged motion acceleration**. It includes the effect of gravity on the motion and is not the IMU specific force. The accelerometer reading is synthesized separately by the sensor layer (`sensors.imu`): the specific force `f_b = R_pairᵀ(Δv/Δt − g_w)` plus the lever arm terms, passed through the error model; see "Sensor readings and state estimation" and Section 5 of docs/architecture.md.

`acceleration_native_w_m_s2` separately records the acceleration provided by PhysX, mass-weighted over the rigid bodies to the vehicle center of mass. It is recorded only when the solver data is available and the corresponding physics step has finished. When it is uninitialized or unavailable, it is recorded as null and is empty in the CSV; it is not recorded as zero. `acceleration_native_source` gives the source. The two accelerations are sampled and numerically defined in different ways, so they may not be exactly equal at every point.

The world-frame angular acceleration is computed by differencing the world-frame angular velocity; if the output is in the body frame, this world-frame average is rotated into the body frame at the end of the step. The body frame has a different attitude at the two times, so body-frame components cannot be subtracted directly.

## Where the motor speed comes from

The rotor joints are fixed. Each rotor applies its limited speed immediately. The physical thrust is the actual coefficient times squared speed in rev/s. Run metadata stores `nominal_thrust_coefficient_n_per_rps2` and backend telemetry stores `motor_thrust_coefficient_n_per_rps2` in canonical rotor order. The basic record uses the nominal command after the launch ramp for `motor_thrust_command_n`. Its difference from `motor_thrust_applied_n` captures coefficient errors and physical limiting. The native `backend.commanded_thrust_n` refers to the backend buffer after those effects.

The rotor order is fixed as back-left BL, back-right BR, front-left FL, front-right FR. The recorded values are non-negative magnitudes; the sign of the reaction torque in the config does not represent a measured mechanical rotation direction.

`motor_speed_source` identifies the limited command, with no physical encoder measurement.

## Stages of force and torque

| Field prefix | What it means |
|---|---|
| `force_command` / `torque_command` | The vehicle force/torque the controller wants |
| `force_allocated` / `torque_allocated` | The target after allocation with the thrust limits of the four rotors taken into account |
| `force_motor` / `torque_motor` | Combined load from the individual rotor thrusts and reaction torques |
| `force_disturbance` / `torque_disturbance` | Body drag from the wind field and vehicle motion |
| `force_submitted` / `torque_submitted` | Sum, about the vehicle center of mass, of the per-rotor submitted values and the explicit additional effects; it is only a diagnostic total and is not submitted as a vehicle-level control quantity |
| `force_net` / `torque_net` | Interval-averaged total net force/torque derived from the actual motion in this physics step |

The submitted values **do not include** the gravity, collision contact, and native damping that PhysX computes on its own, so they are not the sum of all physical effects. The force/torque commands and submitted values are expressed in the body frame at the start of the physics step; the net values derived from motion are expressed in the world frame.

For the current rigid-body assembly with fixed joints, the net effect is computed with the formulas below:

```text
force_net_world = mass × Δ(velocity_world) / Δt
angular_momentum_world = R_body_to_world × inertia_com_body × angular_velocity_body
torque_net_world = Δ(angular_momentum_world) / Δt
```

The angular momentum uses the full inertia tensor and the actual attitude at both end points, so the rotational coupling is kept. These quantities are derived back from the motion and are not measurements from an independent force sensor, so they cannot serve as independent evidence for checking whether the same motion data is correct.

## Recording rate and what has been verified

The JSONL file includes every physics step. At `simulation.dt: 0.005` this means 200 records per simulated second. `logging.every_n_steps` changes only CSV sampling. The final completed step is included on normal completion. End and exception events stay in the JSONL.

A missing reading is written as null or an empty cell. A non-finite number or a wrong vector length raises an error and is not filled with zero. The field sources, units, and time descriptions are also written to a machine-readable schema, so that the data is easy to pass to later analysis programs.



## Diagnostics for the mission and controller

The current `motor_command_rps` includes startup scaling and rotor limits. The backend applies the rotor commands immediately. The environment supplies `external_wrench_b` in body axes about the CoM. Optional `gyroscopic_torque_b_nm` is recorded separately.
