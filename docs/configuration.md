# Experiment Configuration and Extension (schema_version 2)

For the Version6 defaults and per-parameter switches, see [experiments.md](experiments.md). The examples below use the current task and experiment files. See [batch.md](batch.md) for resume and manifest details.

An experiment consists of one YAML file (which can inherit from one or more parents) and optional command-line overrides. All configs are strictly validated before the flight: unknown fields, duplicate keys, NaN/Inf, wrong vector lengths, and a boolean written where a number is expected all raise an error, and default values are not substituted automatically.

## 1. File organization and inheritance

| File | Contents |
|---|---|
| `configs/03_tasks/arl_robot_1.yaml` | Base config: simulation, vehicle, thrusters, scene, logging, recording, default geometric controller, hover in place from an airborne initial state (hold) |
| `configs/03_tasks/helix.yaml` | Inherits the base config: ground takeoff from zero rotor speed + minimum-time helix, completion criterion |
| `configs/03_tasks/helix_moderate.yaml` | Inherits helix: a slower version with the same geometry and a fixed duration (peak about 3.3 m/s), which leaves margin for feedback |
| `configs/04_experiments/helix_wind.yaml` | Fixed-duration helix with wind-driven body drag and explicitly uncalibrated example parameters |

A child file inherits from a parent file with `extends: <relative path>` and only needs to write the differences:

- Mappings are merged level by level, while lists and scalars are replaced as a whole.
- If the `kind` of a section in the child file differs from the parent (for example `trajectory.kind: hold → helix`), the **whole section is replaced** and the parameters of the old kind are not inherited.
- Multi-level inheritance is supported. Circular inheritance raises an error.

For a new experiment, the recommended way is to copy the closest file, rename it, and keep only the fields that need to change.

## 2. Command-line overrides

All commands accept `--set key.path=value` (can be repeated), and the value is parsed as YAML:

```bash
python -m isaac_drone run --visualizer none --livestream 0 --config configs/03_tasks/helix.yaml \
    --set controller.position_kp=[10,10,6] --set trajectory.turns=3 --set simulation.seed=1
# Replace a whole section: switch to hold and turn off the completion criterion
python -m isaac_drone run --visualizer none --livestream 0 --config configs/03_tasks/helix.yaml \
    --set 'trajectory={kind: hold}' --set completion=null
```

The full config after overrides is written to `config.json` in the run directory. The command line itself is recorded in `provenance.argv` of `metadata.json`, together with the git commit and whether there were uncommitted changes.

## 3. What each config section means

| Section | Purpose |
|---|---|
| `simulation` | Physics step `dt`, control decimation, render interval, device, gravity, random seed, duration, native SimulationCfg overrides |
| `recording` | Optional multi-view video (isaaclab backend only) |
| `vehicle` | Asset, rotor geometry, directions, optional gyroscopic inertia, thrust bounds, thrust coefficients, reaction torque ratio, launch and initial conditions |
| `limits` | Flight envelope **shared** by the controller and the trajectory planner: `max_tilt_rad`, `max_yaw_rate_rad_s`, `max_acceleration_m_s2` |
| `controller` | `kind` + the parameters of that controller (see Section 4) |
| `allocation` | Weights and regularization of the bounded weighted allocation |
| `trajectory` | `kind` + the parameters of that trajectory (see Section 5) |
| `completion` | Completion criterion for hovering at the end point; `null` means no criterion (the run succeeds once all steps finish) |
| `effects` | Wind velocity and drag coefficients for the single aerodynamic load |
| `model_mismatch` | Ratio of the plant's actual value to the controller's nominal value: `mass_ratio`, `inertia_ratio`, `thrust_coefficient_ratio`, `reaction_torque_ratio`; all 1 means no mismatch, and the default is all 1 (off) |
| `scene` / `logging` | Ground and lighting; log directory, the experiment name `run_name` used in the run directory name (`null` = the YAML file name), logging interval, flush interval |
| `sensors` (optional) | IMU, magnetometer, barometer, and GPS readings synthesized from ground truth, with their error models (see below); when omitted, the default section in `configs/03_tasks/arl_robot_1.yaml` is used (all on). Turning sensors on or off does not change the flight result |
| `estimation` (optional) | Use `mode: truth` and `kind: null`. Legacy truth configurations may still name an unused passthrough. Shadow and closed-loop estimation require a registered sensor filter. No such filter ships yet. |

`vehicle.launch.spin_up_s`: during spin-up, the reference stays at the start point and the motor command is multiplied by a smooth 0→1 envelope, and the trajectory starts only when spin-up ends. For ground takeoff this value must be > 0. For ground takeoff, the trajectory is anchored to the backend ground truth (the physical placement position); for an airborne start, it is anchored to the state the controller sees (which can be the estimator output).

### Wind and airframe drag

The V6 experiment switches `uncertainty.enabled` and `uncertainty.environment.wind` jointly enable the entire path. Task files without the experiment switches use `effects.wind.enabled` directly. Wind is specified in world coordinates in m/s.

The wind field is the sum of the mean wind `velocity_w_m_s`, the gusts `gusts`, and the OU turbulence `turbulence`. A linear gradient `spatial_gradient_per_s` can also be added:

- **Time window** `start_time_s` / `end_time_s`: outside the window the air is still, and at `start_time_s` the wind appears at full strength. The OU process takes its value from the stationary distribution at reset and evolves at every physics step after that, so the turbulence is already at full strength when the window opens and does not grow gradually from 0. `helix.yaml` sets `start_time_s` to 2 s, which is when spin-up ends.
- **Turbulence** `turbulence.mode`:
  - `axes` (default): each world axis uses an independent OU process, and `time_constant_s` and `stationary_std_w_m_s` each take 3 numbers. To make only one axis random, set the standard deviation of the other two axes to 0.
  - `direction`: a single OU process is used along `direction_w` (normalized automatically), and `time_constant_s` and `stationary_std_w_m_s` each take 1 number. `[1, 0, 0]`, `[0, 1, 0]`, and `[0, 0, 1]` mean a single axis, and `[1, 1, 0]` means 45° in the horizontal plane.
- **Gusts** `gusts`: each item needs `start_time_s`, `duration_s`, `delta_velocity_w_m_s`, and `shape`. `one_minus_cosine` (default) rises smoothly and then falls back. `step` appears instantly at `start_time_s` and disappears instantly when the duration ends, and `duration_s: null` means it lasts until the end.

Supply a dissipative 3×3 linear drag matrix (kg/s), a nonnegative quadratic vector (kg/m), a dissipative 3×3 angular damping matrix (N m s) and the pressure centre relative to the CoM (m). See `configs/02_modules/environment/wind_demo.yaml` for uncalibrated examples. The physics backend receives the load once. The commands below change only the turbulence direction and the gust schedule.

```bash
python -m isaac_drone run --visualizer none --config configs/04_experiments/helix_wind.yaml --set 'effects.wind.turbulence.direction_w=[0,0,1]'
python -m isaac_drone run --visualizer none --config configs/04_experiments/helix_wind.yaml --set 'effects.wind.gusts=[{start_time_s: 6.0, duration_s: 2.0, delta_velocity_w_m_s: [0,0,-2], shape: step}]'
```

### Sensors and state estimation (`sensors`, `estimation`)

At the end of each physics step, `sensors` synthesizes four kinds of readings from the ground truth at the start and end of the step and writes them to the `sensors` field of `telemetry.jsonl` (see docs/telemetry.md). The error models follow the MATLAB documentation for `imuSensor` (`accelparams` / `gyroparams` / `magparams`), `altimeterSensor`, and `gpsSensor`. The parameter names match MATLAB one to one (in lowercase with underscores), and the default values are taken from the devices on the Pixhawk 6C: ICM-42688-P, IST8310, MS5611, and ZED-F9P-class RTK. For the formulas, see Section 5 of docs/architecture.md.

General rules:

- Every sensor has `enabled`, `rate_hz`, and `delay_s`. The sample rate must divide the physics step rate 1/dt (at 200 Hz it can be 200, 100, 50, 40, 25, 20, 10 …), and the delay must be an integer multiple of dt (the GPS default is 0.12 s = 24 steps).
- The mounting position `position_b_m` is relative to the origin of the root link (`base_link`). The lever arm relative to the center of mass is computed automatically from the backend's mass properties (the IMU is at the origin by default, so the lever arm is r = −com_b). `orientation_rpy_rad` is the Z-Y-X Euler angles of the sensor frame relative to the body frame.
- Random numbers are derived from `SeedSequence([simulation.seed, fixed domain tag])`, with one substream per sensor, and they do not overlap with the `SeedSequence(seed)` used by the wind field/OU disturbance. So `simulation.seed` determines both the disturbance and the sensor noise, while turning sensors on or off or changing sensor parameters does not change the flight result.
- `noise_type`: the (one-sided) spectral density given in datasheets corresponds to MATLAB's default `double-sided`, where the per-sample σ = density·√(fs/2) (10 × density at 200 Hz); for `single-sided`, σ = density·√fs.

| Section | Contents |
|---|---|
| `imu.accelerometer` / `imu.gyroscope` | MATLAB parameters: `measurement_range` (`null` = no saturation), `resolution` (0 = no quantization), `constant_bias`, `axes_misalignment` (in percent: a scalar = all off-diagonal elements; a 3-element vector or 3×3 matrix follows the MATLAB rules), `noise_density`, `bias_instability`, `random_walk`, `noise_type`, `temperature_bias`, `temperature_scale_factor`; the gyroscope also has `acceleration_bias` (g-sensitivity, multiplied by the specific force in the sensor frame). `bias_instability` is the stationary standard deviation of a Gauss-Markov process, and `bias_instability_time_constant_s` is its correlation time (MATLAB uses a 1/f filter; here only the statistics are reproduced, not the sample-by-sample values). The temperature bias and temperature scale factor terms are nonzero only when `temperature_c` differs from 25 °C |
| `imu.vibration` | Rotor vibration term that is not part of MATLAB: white-noise standard deviation of the accelerometer/gyroscope (value at hover); with `scale_with_thrust: true` it scales with total thrust/weight |
| `magnetometer` | `field_w_ut` is the constant geomagnetic field in the world frame (ENU); `motor_interference_b_ut_per_n15` is the motor current interference coefficient, multiplied by Σ T_i^1.5 (`applied_thrust_n`); `model` holds the parameters with the same names as in magparams |
| `barometer` | `altimeterSensor`: `constant_bias_m`, `noise_density_m_sqrt_hz`, `bias_instability_m`, `decay_factor`. The bias instability follows the recursion β(k) = decay·β(k−1) + σ·w; decay 0 gives white noise and 1 gives a random walk, and the stationary standard deviation is σ/√(1−decay²) |
| `gps` | `gpsSensor`: `profile` is `rtk` or `standard`. For the four numeric items (`horizontal_accuracy_m`, `vertical_accuracy_m`, `velocity_accuracy_m_s`, `decay_factor`), `null` uses the profile value and a number overrides it. The position error on each axis is e(k) = decay·e(k−1) + σ·w, and the velocity error is white noise; the output is the local ENU position/velocity of the antenna |

```bash
# Record the standard GPS profile while flying on truth
python -m isaac_drone run --visualizer none --livestream 0 --config configs/03_tasks/helix.yaml --set sensors.gps.profile=standard
# Turn off the sensors (the flight result does not change; the readings are just not recorded)
python -m isaac_drone run --visualizer none --livestream 0 --set sensors.enabled=false
```

For an airborne start, the `closed_loop` trajectory is anchored to the estimator output at t=0. The helix requires the initial angular speed to be below 0.001 rad/s, and a noisy estimate may raise an error at reset, so initialization has to be handled when a real filter is connected (align first, then release).

## 4. Controller

### `geometric`: default PID + Lee SO(3)

See [CAPE experiments](cape.md) for alternative position loops and direct rotor control.

This controller consists of a position-loop PID and an SO(3) attitude PD, and includes jerk/snap and full-inertia feedforward.

| Parameter | Meaning |
|---|---|
| `position_kp` [s⁻²] | P: position error → acceleration |
| `velocity_kd` [s⁻¹] | D: velocity error → acceleration |
| `position_ki` [s⁻³] | I: integral of position error → acceleration; on by default (base config `[1.5, 1.5, 0.5]`, `helix.yaml` `[2, 2, 0.5]`); set an axis to 0 to turn off the integral on that axis |
| `integral_limit_m_s` [m·s] | Per-axis upper limit of the position error integral; the integral stops growing when allocation saturates or the thrust direction is limited |
| `attitude_kp` [N·m/rad], `angular_rate_kd` [N·m·s/rad] | Direct torque gains of the attitude-loop PD (the attitude loop has no integral term) |

The position-loop PID in `helix.yaml` (kp `[20, 20, 16]`, kd `[9, 9, 7]`, ki `[2, 2, 0.5]`) was tuned in Isaac on 2026-10-20, using the tracking error at the same time instants of the undisturbed helix. The error decreases monotonically with D, but the larger D is, the more easily the numerical differentiation of the feedback force under the OU force disturbance saturates the motors (at σ=2 N, 1.1% for kd 9 and 14% for kd 20), so kd 9 was chosen. kp has almost no effect on the undisturbed error. The smaller ki is, the better, so the smallest tested value was chosen. For the ideal double-integrator closed loop `s³ + kd s² + kp s + ki`, the stability limit is `ki < kp·kd`.

## 5. Trajectory

A trajectory is made of several **geometric segments**. Each segment is traversed with a rest-to-rest time law, and at the end the vehicle hovers at the end point indefinitely (phase name `hold`). When the duration is a number, a ninth-degree polynomial (C4) is used; when it is `null`, the minimum time of an "accelerate-cruise-decelerate" profile is planned from the actual mass, inertia, allocation matrix and thrust limits (this requires `thrust_utilization`). All segments go through nominal feasibility screening before the flight (thrust, tilt, yaw rate, acceleration).

### `hold`

The parameters are `position_w_m` (`null` means the actual center of mass after reset) and `yaw_rad` (`null` means the actual heading).

### `helix`

The phases are, in order, `takeoff` (vertical climb in place), `helix` (cylindrical helix climb with constant radius), and `hold`. The parameters are: `takeoff_height_m`, `takeoff_duration_s`, `radius_m`, `turns` (positive is counterclockwise seen from +Z; can be negative or fractional), `climb_height_m`, `helix_duration_s`, `initial_phase_rad`, `yaw_mode` (`fixed`/`tangent`), `yaw_offset_rad`, `thrust_utilization`, `rest_speed_tolerance_m_s`, `rest_angular_speed_tolerance_rad_s` (the vehicle must be at rest at reset). For the math, see [spiral_math.md](spiral_math.md).

## 6. Adding a controller or trajectory

Both kinds of plugins consist of a parameter dataclass and a registered factory function. The parameters are strictly parsed by `isaac_drone.a_infrastructure.common.params` (which supports `float`, `int`, `bool`, `str`, `Literal`, `Vec3`, `X | None`, and so on), and range checks go in `__post_init__`.

**Controller** (`isaac_drone/c_flight_control/controllers/my_controller.py`; import it once in `isaac_drone/c_flight_control/controllers/__init__.py` to register it):

```python
@dataclass(frozen=True)
class MyGains:
    kp: Vec3

class MyController:
    output = "wrench"            # or "rotor_thrust": outputs per-rotor thrust directly (e.g. a learned policy), only clipped to the limits
    def __init__(self, gains, vehicle, limits): ...   # vehicle: actual mass/inertia/allocation matrix/thrust limits/control period
    def reset(self): ...
    def compute(self, state, setpoint, dt_s): ...      # returns a Wrench (body frame, about the center of mass) or per-rotor thrust
    def notify_allocation(self, result): ...           # allocation result, used for anti-windup; can be ignored
    def diagnostics(self): ...                         # desired attitude/angular velocity (written to telemetry) and any other details

@CONTROLLERS.register("my_controller", params=MyGains)
def build(params, *, vehicle, limits):
    return MyController(params, vehicle, limits)
```

It is also possible to skip registration and pass a controller instance directly to `MotionControlLoop(config, backend, controller=...)`.

**Trajectory**: a new trajectory needs to inherit from `SegmentedTrajectory`, implement `_build(position_w, yaw_rad)`, and return `(segment list, end position, end yaw)`. Each `Segment` needs to provide `setpoint(progress)` (which maps the progress and its 1st–4th derivatives to position through snap and yaw), the path length, the yaw change, and the duration (`None` means minimum-time). It then gets minimum-time planning, feasibility screening, phase division, the completion criterion, trajectory overlay display, and per-phase metrics automatically. See `isaac_drone/c_flight_control/l1_trajectory/helix.py` for reference.

## 7. Batch experiments

Robustness experiments follow the approach of Kidambi (IEEE Access 2025) and sweep over parameter mismatch and disturbance strength, for example:

```bash
python -m isaac_drone sweep --config configs/03_tasks/helix_moderate.yaml --grid model_mismatch.mass_ratio=[0.75,0.9,1.0,1.15,1.3]
python -m isaac_drone sweep --config configs/04_experiments/helix_wind.yaml \
    --grid 'effects.wind.turbulence.stationary_std_w_m_s=[0,0.5,1]' --grid 'seeds.environment=[0,1,2,3,4]'
```

```bash
# Isaac Sim sweep. Each point gets a separate process and run directory.
python -m isaac_drone sweep --config configs/03_tasks/helix.yaml \
    --grid 'controller.position_ki=[[0,0,0],[3,3,2],[6,6,4]]' \
    --grid 'controller.velocity_kd=[[6,6,4],[7,7,5]]' \
    --rank helix.position_error_max_m
# Compare several runs (a single phase can be compared on its own)
python -m isaac_drone compare runs/<A> runs/<B> --labels no_integral integral --phase helix
```

Before a sweep starts, the configs of all points are validated. If a single point diverges, it is only recorded as failed and the sweep continues. The results are written to `runs/sweep_<MMDD-HHMM>/summary.{csv,json,md}`, sorted in ascending order of the `--rank` metric. The run directory of each point is `points/<index>/`, where the index is the `index` column in the summary. For metric names, see `isaac_drone/f_data/evaluation/metrics.py` (write the name directly for an overall metric, and `phase.metric` for a per-phase metric).

## 8. Migrating from schema_version 1

| v1 | v2 |
|---|---|
| `control:` (gains and limits mixed together) | `limits:` (`max_tilt_rad`, `max_yaw_rate_rad_s`, `max_acceleration_m_s2`) + `controller: {kind: geometric, gains}` |
| `trajectory: {kind, hold: {...}, spiral: {...}, completion: {...}}` | `trajectory: {kind: hold/helix, parameters of that kind}` + top-level `completion:` |
| `trajectory.spiral.start_delay_s` | `vehicle.launch.spin_up_s` |
| `spiral_duration_s` | `helix_duration_s` |
| `initial_speed_tolerance_m_s`, `initial_angular_speed_tolerance_rad_s` | `rest_speed_tolerance_m_s`, `rest_angular_speed_tolerance_rad_s` |
| `kind: spiral` alias | Removed; use `helix` |
| `configs/arl_robot_1_helix.yaml` | `configs/03_tasks/helix.yaml` (`extends: arl_robot_1.yaml`) |
| Telemetry `mission_phase`: `delay/takeoff/spiral/hold` | `spin_up/takeoff/helix/hold` |
