"""Acquisition-time ESKF with bounded rewind and replay on the physics clock."""

from __future__ import annotations

from copy import deepcopy

import numpy as np

from isaac_drone.a_infrastructure.common.params import params_to_dict, parse_params
from isaac_drone.a_infrastructure.common.rotations import matrix_to_quaternion, quaternion_to_matrix
from isaac_drone.a_infrastructure.common.types import VehicleState
from isaac_drone.a_infrastructure.common.validation import ConfigurationError, finite_scalar, numeric_array
from isaac_drone.e_sensing.sensors import SENSOR_ORDER, delay_steps, sample_divisor

from .fusion import EskfParams, InertialModel, Snapshot

CHANNELS = {
    "imu": ("accelerometer_m_s2", "gyroscope_rad_s"),
    "magnetometer": ("magnetic_field_ut",),
    "barometer": ("altitude_m",),
    "gps": ("position_w_m", "velocity_w_m_s"),
}


def validate_eskf(section, sensors, dt):
    params = parse_params(EskfParams, section.get("params", {}), "estimation.params")
    imu = sensors["imu"]
    if (
        not sensors["enabled"]
        or not imu["enabled"]
        or imu["delay_s"] != 0
        or sample_divisor(imu["rate_hz"], dt, "sensors.imu") != 1
    ):
        raise ConfigurationError("eskf requires an enabled sensors.imu at the physics rate with delay_s=0")
    if sensors["gps"]["enabled"] and sensors["gps"]["decay_factor"] == 1 and params.gps_position_std_m is None:
        raise ConfigurationError("GPS random walk has no stationary variance. Set estimation.params.gps_position_std_m")
    return params


class ESKF:
    kind = "eskf"

    def __init__(self, section, sensors, simulation, initial_state):
        self.dt = float(simulation["dt"])
        self.params = validate_eskf(section, sensors, self.dt)
        self.sensors = sensors
        self.gravity = simulation["gravity"]
        self.initial = initial_state
        self.delays = {
            name: delay_steps(sensors[name]["delay_s"], self.dt, name)
            for name in SENSOR_ORDER
            if sensors[name]["enabled"]
        }
        self.max_delay = max(self.delays.values())
        self.model = None

    def bind(self, com_b, root_position_w, pairing):
        """Use commanded placement and nominal geometry, before any IMU samples exist."""
        self.model = InertialModel(self.params, self.sensors, self.gravity, self.dt, com_b, pairing)
        r = quaternion_to_matrix(self.initial["quaternion_wxyz"])
        arm = r @ com_b
        spin = np.asarray(self.initial["ang_vel"])
        self.prior = Snapshot(
            np.asarray(root_position_w) + arm,
            np.asarray(self.initial["lin_vel"]) + np.cross(spin, arm),
            r,
            np.zeros(3),
            np.zeros(3),
            r.T @ spin,
            self.params.prior(),
        )

    def reset(self):
        if self.model is None:
            raise RuntimeError("Bind ESKF launch geometry before reset")
        self.step = 0
        self.history = {0: self.prior}
        self.events = {}
        self.last = {"nis": {}, "accepted": {}, "acquisition_time_s": {}, "replayed_steps": 0}

    def _unpack(self, readings, now):
        if not readings or readings.get("imu") is None:
            raise ValueError("Missing synchronous ESKF IMU sample")
        incoming = {}
        for name, sample in readings.items():
            if sample is None:
                continue
            if name not in self.delays:
                raise ValueError(f"Unexpected ESKF channel {name}")
            time = finite_scalar(sample["time_s"], name)
            tick = round(time / self.dt)
            if tick < 1 or not 0 <= now - tick <= self.delays[name] or abs(time - tick * self.dt) > 1e-9:
                raise ValueError(f"Invalid or stale {name} timestamp {time} at step {now}")
            if name in self.events.get(tick, {}):
                raise ValueError(f"Duplicate {name} at {time}")
            values = {
                k: finite_scalar(sample[k], k) if k == "altitude_m" else numeric_array(sample[k], (3,), k)
                for k in CHANNELS[name]
            }
            incoming[name] = (tick, values)
        return incoming

    def update(self, readings):
        """Rebuild posteriors starting immediately before the earliest newly released sample."""
        now = self.step + 1
        incoming = self._unpack(readings, now)
        first = min(t for t, _ in incoming.values())
        for name, (tick, values) in incoming.items():
            self.events.setdefault(tick, {})[name] = values
        s = self.history[first - 1]
        last = {"nis": {}, "accepted": {}, "acquisition_time_s": {}, "replayed_steps": now - first}
        for tick in range(first, now + 1):
            event = self.events[tick]
            s = self.model.predict(s, event["imu"])
            # At equal timestamps always fuse mag, baro, GPS in the same order.
            for name in SENSOR_ORDER[1:]:
                if name in event:
                    s, nis, accepted = self.model.correct(s, name, event[name])
                    if name in incoming and incoming[name][0] == tick:
                        last["nis"][name] = nis
                        last["accepted"][name] = accepted
                        last["acquisition_time_s"][name] = tick * self.dt
            self.history[tick] = s
        self.step = now
        self.last = last
        # Keep the predecessor needed by the oldest possible measurement on the next step.
        self.history.pop(now - self.max_delay - 1, None)
        self.events.pop(now - self.max_delay, None)

    def read_state(self, time_s):
        if abs(finite_scalar(time_s, "time_s") - self.step * self.dt) > 1e-9:
            raise ValueError("ESKF query must match current time")
        s = self.history[self.step]
        return VehicleState(time_s, s.p, matrix_to_quaternion(s.rotation), s.v, s.omega)

    def describe(self):
        return {
            "params": params_to_dict(self.params),
            "delay_steps": dict(self.delays),
            "error_state_order": ["position_w", "velocity_w", "attitude_b", "gyro_bias_b", "accel_bias_b"],
            "measurement_variances": {
                key: np.diag(value).tolist() for key, value in self.model.noise.items() if key in self.delays
            },
        }

    def diagnostics(self):
        s = self.history[self.step]
        return {
            **deepcopy(self.last),
            "covariance_diag": np.diag(s.cov).tolist(),
            "gyro_bias_b_rad_s": s.bg.tolist(),
            "accel_bias_b_m_s2": s.ba.tolist(),
        }
