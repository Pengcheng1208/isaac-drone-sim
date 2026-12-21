# Experiment Configuration and Extension (schema_version 2)

For the Version6 defaults and per-parameter switches, see [experiments.md](experiments.md). The examples below use the current task and experiment files. See [batch.md](batch.md) for resume and manifest details.

An experiment consists of one YAML file (which can inherit from one or more parents) and optional command-line overrides. All configs are strictly validated before the flight: unknown fields, duplicate keys, NaN/Inf, wrong vector lengths, and a boolean written where a number is expected all raise an error, and controller defaults are selected by method.

## 1. File organization and inheritance

| File | Contents |
|---|---|
| `configs/04_experiments/default.yaml` | Default for both the CLI and Python loader. Selects the hold task with physical disturbances off. |
| `configs/03_tasks/base.yaml` | Shared task settings. Each runnable task adds a trajectory and completion policy. |
| `configs/03_tasks/hold.yaml` | Stationary hover from an airborne initial state |
| `configs/03_tasks/helix.yaml` | Ground launch, prescribed-speed helix, automatic simulation duration and endpoint hover checks |
| `configs/04_experiments/helix_moderate.yaml` | Same geometry and acceleration, cruise at 2 m/s |
| `configs/04_experiments/helix_wind.yaml` | Same timing as the standard helix with uncalibrated wind and drag parameters |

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
    --set 'trajectory={kind: hold}' --set completion=null --duration 10
```

The full config after overrides is written to `config.json` in the run directory. The command line itself is recorded in `provenance.argv` of `metadata.json`, together with the git commit and whether there were uncommitted changes.

## 3. What each config section means

| Section | Purpose |
|---|---|
| `simulation` | Physics step `dt`, control decimation, render interval, device, gravity, random seed, duration, native SimulationCfg overrides |
| `recording` | Optional multi-view video (isaaclab backend only) |
| `vehicle` | Asset, rotor geometry, directions, optional gyroscopic inertia, thrust bounds, thrust coefficients, reaction torque ratio, launch and initial conditions |
| `limits` | Flight envelope **shared** by the controller and the trajectory planner: `max_tilt_rad`, `max_yaw_rate_rad_s`, `max_acceleration_m_s2` |
| `controller` | Architecture, control methods and explicit overrides (see Section 4) |
| `controller_defaults` | Shared gains grouped by method. Only the selected values are copied into the resolved controller. |
| `allocation` | Weights and regularization of the bounded weighted allocation |
| `trajectory` | `kind` + the parameters of that trajectory (see Section 5) |
| `completion` | Completion criterion for hovering at the end point; `null` means no criterion (the run succeeds once all steps finish) |
| `effects` | Wind velocity and drag coefficients for the single aerodynamic load |
| `model_mismatch` | Plant-to-controller ratios for mass, inertia, thrust coefficient and reaction torque, plus `com_offset_b_m` for the signed CoM error. Neutral ratios are 1 and the neutral offset is [0, 0, 0]. |
| `scene` / `logging` | Ground and lighting; log directory, the experiment name `run_name` used in the run directory name (`null` = the YAML file name), logging interval, flush interval |
| `sensors` (optional) | [Pixhawk profile](../configs/02_modules/sensors/pixhawk.yaml) for sampling, intrinsic errors and timing. Legacy configurations that omit the section leave sampling disabled. |
| `estimation` (optional) | Use `mode: truth` and `kind: null`. Legacy truth configurations may still name an unused passthrough. For estimated feedback select `mode: closed_loop`, `kind: eskf` and optional `params`. See the [ESKF profile](../configs/02_modules/estimation/eskf.yaml). |

`vehicle.launch.spin_up_s`: during spin-up, the reference stays at the start point and the motor command is multiplied by a smooth 0→1 envelope, and the trajectory starts only when spin-up ends. For ground takeoff this value must be > 0. For ground takeoff, the trajectory is anchored to the backend ground truth (the physical placement position); for an airborne start, it is anchored to the state the controller sees (which can be the estimator output).

### Center of mass identification error

Enable both `uncertainty.enabled` and `uncertainty.model.center_of_mass` in experiment profiles. Set `model_mismatch.com_offset_b_m` to three finite numbers in body XYZ order, in metres. This is the physical CoM minus the controller's assumed CoM. Missing offsets in older profiles default to zero. The physical vehicle, truth feedback and sensor mounts stay unchanged. The controller sees the corresponding nominal moment arms in both architectures. See [the paired example](../configs/04_experiments/helix_com.yaml).

### Rotor coefficient errors

The controller uses the midpoint of `vehicle.thrusters.thrust_const_range` in N/(rev/s)². Keep the midpoint fixed when editing the spread. In experiment profiles enable `uncertainty.enabled` and select either or both of the following.

- `uncertainty.model.thrust_coefficient` applies `model_mismatch.thrust_coefficient_ratio` to the plant across all rotors. Its neutral value is 1.
- `uncertainty.actuator.thrust_coefficient` samples independently and uniformly over the configured interval before the common scale factor. The seed is `seeds.actuator`, falling back to `simulation.seed`. Replaying the same seed reproduces the same hardware variation. No independent variation is sampled without the experiment switch.

The command conversion and the controller's saturation feedback use nominal limits. The backend applies physical limits and records the actual thrust. See [the four paired cases](../configs/README.md).

### Wind and airframe drag

The V6 experiment switches `uncertainty.enabled` and `uncertainty.environment.wind` jointly enable the entire path. Task files without the experiment switches use `effects.wind.enabled` directly. Wind is specified in world coordinates in m/s.

The wind field is the sum of the mean wind `velocity_w_m_s`, the gusts `gusts`, and the OU turbulence `turbulence`. A linear gradient `spatial_gradient_per_s` can also be added:

- **Time window** `start_time_s` / `end_time_s`: outside the window the air is still, and at `start_time_s` the wind appears at full strength. The OU process takes its value from the stationary distribution at reset and evolves at every physics step after that, so the turbulence is already at full strength when the window opens and does not grow gradually from 0. Ground launches use `start_time_s: null` to follow the final `vehicle.launch.spin_up_s` (default 2 s). A numeric value schedules the wind independently.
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
- Every enabled channel uses its configured noise, bias and timing in both feedback modes. Physical uncertainty switches do not alter sensor parameters. Remove the old sensor switch group from experiment files and sweeps.
- `seeds.sensors` in the Pixhawk profile defaults to `simulation.seed`. A dedicated domain tag and independent per-sensor streams keep the sensor draws separate from wind and rotor draws.
- In `truth` mode, readings are logged independently of controller feedback. The 15-state ESKF in `closed_loop` requires an undelayed IMU at the physics rate. Enabled aiding sensors update at their own rates. GPS delay is a simulation setting, not a measured F9P specification. The estimator update receives only measured values and acquisition times.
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

For an airborne start, the `closed_loop` trajectory is anchored to the estimator output at t=0. The ESKF starts from the specified launch pose, nominal CoM and configured velocities, with zero initial bias estimates. See [equations and timing](eskf.md). The cascaded attitude reference uses analytic jerk and snap only. See [the angular feedforward equations](spiral_math.md).

## 4. Controller

For cascaded control, use `architecture: cascaded` with `position` and `attitude`. For direct rotor commands, use `architecture: full_state` with `algorithm`. Changing architecture in a child YAML replaces the controller selection. The loader selects gains after applying CLI and sweep overrides. Explicit controller parameters take priority over the selected defaults. The resolved configuration records the derived registry name in `controller.kind`.

```bash
python -m isaac_drone validate --set controller.position=rise
python -m isaac_drone validate --set 'controller={architecture: full_state, algorithm: nominal_nmpc}'
```

### `geometric`: default PID + Lee SO(3)

See [CAPE experiments](cape.md) for alternative position loops and direct rotor control.

This controller consists of a position-loop PID and an SO(3) attitude PD, and includes jerk/snap and full-inertia feedforward.

| Parameter | Meaning |
|---|---|
| `position_kp` [s⁻²] | P: position error → acceleration |
| `velocity_kd` [s⁻¹] | D: velocity error → acceleration |
| `position_ki` [s⁻³] | I: integral of position error → acceleration; on by default (`[0.5, 0.5, 0.5]`); set an axis to 0 to turn off the integral on that axis |
| `integral_limit_m_s` [m·s] | Per-axis upper limit of the position error integral; the integral stops growing when allocation saturates or the thrust direction is limited |
| `attitude_kp` [N·m/rad], `angular_rate_kd` [N·m·s/rad] | Direct torque gains of the attitude-loop PD (the attitude loop has no integral term) |

The shared position PID in [geometric.yaml](../configs/01_base/controllers/geometric.yaml) uses XYZ gains **Kp [5, 5, 8], Kd [6, 6, 4], Ki [0.5, 0.5, 0.5]**. All PID profiles use the same values with truth and ESKF. The D term multiplies velocity error directly. The cascaded CAPE grid varies only the position method. Its PID row uses these shared gains. RISE and NMPC settings come from [cape.yaml](../configs/01_base/controllers/cape.yaml). These gains were selected on the synthetic CPU backend. See [the validation conditions](experiments.md#pid-baseline).

The previous helix gains (Kp [20, 20, 16], Kd [9, 9, 7], Ki [2, 2, 0.5]) and the previous ESKF pair (Kp [5, 5, 8], Kd [2.5, 2.5, 4], Ki [0.5, 0.5, 0.5]) were used with a different angular feedforward law. To reproduce those runs use the previous revision and the original config snapshots. Old controller YAML containing the removed derivative smoothing parameter must omit it when migrating.

## 5. Trajectory

Each geometric segment carries a rest-to-rest speed profile. Feasibility screening checks thrust, tilt, yaw rate and total acceleration before flight. A failed check leaves the experiment inputs unchanged and stops the run.

### `hold`

The parameters are `position_w_m` (`null` means the actual center of mass after reset) and `yaw_rad` (`null` means the actual heading).

### Moving paths

`line` travels `distance_m` along the initial horizontal heading. The [fixed-heading experiments](trajectory_comparison.md) use `circle` (radius_m), `square` (side_m and corner_setback_m), `figure_eight` (x_amplitude_m, y_amplitude_m and height_m) and `helix` (yaw_mode fixed). All moving paths inherit `takeoff.yaml` and `completion.yaml`. The launch uses its own `takeoff_acceleration_m_s2`. A fixed `start_hover_s` separates the vertical climb from the path. At release, the state must have met the four `entry_*_tolerance_*` bounds for `entry_dwell_s`. The run aborts on an unsettled start. No state is overwritten. See [phase recording](telemetry.md).

### Turns and heading

The four comparison profiles default to `turns: 5`, `yaw_mode: fixed` and `yaw_offset_rad: 0.0`. The entire flight path has one acceleration and one braking ramp. Circle, square and figure eight use signed whole laps. One eight includes both lobes. Negative turns traverse the same curve backwards. Set `path_rotation_rad` to rotate a closed path around its departure point relative to its initial heading. Helix uses `initial_phase_rad` and allows signed fractional turns. The total climb is shared across all turns.

With `yaw_mode: tangent`, the heading follows the horizontal tangent. Both modes apply the yaw offset and blend the initial yaw difference during the first acceleration. The old tangent helix regression explicitly selects tangent mode. For comparisons of archived one-lap runs set `turns: 1` in the closed-path profile.

### `helix`

Set `trajectory.cruise_speed_m_s` along the 3D path and `trajectory.max_tangential_acceleration_m_s2` for the peak rate of speed change. Both must be positive and present after inheritance. The default is 3.0 for each. The ninth-degree ramp is symmetric. A short path raises an error if the requested cruise speed cannot be reached. See [spiral_math.md](spiral_math.md).

Geometry uses `takeoff_height_m`, `radius_m`, signed `turns`, `climb_height_m` and `initial_phase_rad`. Heading uses `yaw_mode` and `yaw_offset_rad`. The rest tolerances constrain initial motion. Use `simulation.duration_s: null` for moving paths to include spin-up, ascent, the start hover, the entire path, the configured maximum hold window and two physics steps for sampled transitions. A numeric run cap does not change the trajectory. Pure hold requires a numeric duration.

## 6. Adding a controller or trajectory

Both kinds of plugins consist of a parameter dataclass and a registered factory function. The parameters are strictly parsed by `isaac_drone.a_infrastructure.common.params` (which supports `float`, `int`, `bool`, `str`, `Literal`, `Vec3`, `X | None`, and so on), and range checks go in `__post_init__`.

**Controller** (`isaac_drone/c_flight_control/controllers/my_controller.py`; import it once in `isaac_drone/c_flight_control/controllers/__init__.py` to register it):

```python
@dataclass(frozen=True)
class MyGains:
    kp: Vec3

class MyController:
    output = "wrench"            # or "rotor_thrust": outputs per-rotor thrust directly (e.g. a learned policy), only clipped to the limits
    def __init__(self, gains, vehicle, limits): ...   # vehicle: nominal mass/inertia/allocation matrix/thrust limits/control period
    def reset(self): ...
    def compute(self, state, setpoint, dt_s): ...      # returns a Wrench (body frame, about the center of mass) or per-rotor thrust
    def notify_allocation(self, result): ...           # allocation result, used for anti-windup; can be ignored
    def diagnostics(self): ...                         # desired attitude/angular velocity (written to telemetry) and any other details

@CONTROLLERS.register("my_controller", params=MyGains)
def build(params, *, vehicle, limits):
    return MyController(params, vehicle, limits)
```

Select the registered controller with `controller: {architecture: full_state, algorithm: my_controller, kp: [1, 1, 1]}`. It is also possible to skip registration and pass a controller instance directly to `MotionControlLoop(config, backend, controller=...)`.

To share the launch, extend `FlightParams` with a path length property, then implement `FlightTrajectory._build_path(entry, law)`. Return one `Segment` with `is_path=True` and the supplied law. Its reference must start at the supplied stationary pose and finish at rest. See `line.py`. Each `Segment` supplies a setpoint function of normalized arc length and its first four derivatives, path length, yaw change and a `CruiseTimeLaw`. See `isaac_drone/c_flight_control/l1_trajectory/helix.py`.

## 7. Batch experiments

Robustness experiments follow the approach of Kidambi (IEEE Access 2025) and sweep over parameter mismatch and disturbance strength, for example:

```bash
python -m isaac_drone sweep --config configs/04_experiments/helix_moderate.yaml --grid model_mismatch.mass_ratio=[0.75,0.9,1.0,1.15,1.3]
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
