"""World thrust → desired attitude and thrust → body torque, once per control tick."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, fields

import numpy as np

from isaac_drone.a_infrastructure.common.params import Vec3
from isaac_drone.a_infrastructure.common.rotations import quaternion_to_matrix
from isaac_drone.a_infrastructure.common.types import MassProperties, TrajectorySetpoint, VehicleState, Wrench
from isaac_drone.a_infrastructure.common.validation import finite_array, finite_scalar, positive_dt
from isaac_drone.c_flight_control.l4_allocation.allocator import AllocationResult

from ..l2_position.pid import PositionPID
from ..l3_attitude.geometric import GeometricAttitude
from ..l3_attitude.reference import AttitudeReference
from .base import CONTROLLERS, ControllerDiagnostics, FlightLimits, VehicleModel


@dataclass(frozen=True)
class GeometricGains:
    """``controller: {kind: geometric}`` gains; limits come from the shared ``limits:`` section.

    position_kp [s^-2], velocity_kd [s^-1], position_ki [s^-3] (0 disables an axis),
    integral_limit_m_s [m s], attitude_kp [N m/rad], angular_rate_kd [N m s/rad].
    """

    position_kp: Vec3
    velocity_kd: Vec3
    position_ki: Vec3
    integral_limit_m_s: Vec3
    attitude_kp: Vec3
    angular_rate_kd: Vec3
    derivative_tau_s: float = 0.0

    def __post_init__(self):
        if finite_scalar(self.derivative_tau_s, "derivative_tau_s") < 0:
            raise ValueError("derivative_tau_s must be nonnegative")
        for name in _GAIN_NAMES:
            value = finite_array(getattr(self, name), (3,), name)
            if np.any(value < 0):
                raise ValueError(f"{name} must be nonnegative")
            object.__setattr__(self, name, tuple(value))


_GAIN_NAMES = tuple(f.name for f in fields(GeometricGains) if f.name != "derivative_tau_s")


class CascadedController:
    """All five outer loops use exactly this thrust-to-attitude and moment path."""

    output = "wrench"

    def __init__(self, position, mass_kg, yaw_limit, inertia, kp, kd, derivative_tau_s=0.0):
        self.position = position
        self.reference = AttitudeReference(mass_kg, yaw_limit, derivative_tau_s)
        self.attitude = GeometricAttitude(np.asarray(kp), np.asarray(kd), inertia)
        self._last_time = None

    def bind_reference(self, sample):
        if hasattr(self.position, "bind_reference"):
            self.position.bind_reference(sample)

    def reset(self) -> None:
        self.position.reset()
        self.reference.reset()
        self.attitude.signals = {}
        self._last_time = None

    def compute(self, state: VehicleState, setpoint: TrajectorySetpoint, dt_s: float) -> Wrench:
        dt = positive_dt(dt_s)
        time = finite_scalar(state.time_s, "state.time_s")
        if self._last_time is not None and time <= self._last_time:
            raise ValueError("state.time_s must increase between compute calls; reset after a simulation reset")
        rotation = quaternion_to_matrix(state.quaternion_wxyz)
        omega = finite_array(state.angular_velocity_b, (3,), "state.angular_velocity_b")

        force, limited = self.position.compute(state, setpoint, dt)
        target = self.reference.compute(rotation, setpoint, force, limited, dt)
        torque = self.attitude.compute(rotation, omega, target)

        wrench = Wrench(np.array([0.0, 0.0, target.thrust_n]), torque)
        self._last_time = time
        return wrench

    def notify_allocation(self, result: AllocationResult) -> None:
        self.position.notify_allocation(result.residual)

    @property
    def desired_rotation_w(self) -> np.ndarray:
        return self.reference.target.rotation_w.copy()

    @property
    def desired_angular_velocity_d(self) -> np.ndarray:
        return self.reference.target.angular_velocity_d.copy()

    @property
    def desired_angular_acceleration_d(self) -> np.ndarray:
        return self.reference.target.angular_acceleration_d.copy()

    @property
    def force_derivative_source(self) -> str:
        return self.reference.source

    def diagnostics(self) -> ControllerDiagnostics:
        """Copy the signals held with the most recent command, in their original frames."""

        def snapshot(signals):
            return {name: value.tolist() if isinstance(value, np.ndarray) else value for name, value in signals.items()}

        return ControllerDiagnostics(
            self.desired_rotation_w,
            self.desired_angular_velocity_d,
            {
                "force_derivative_source": self.force_derivative_source,
                "position_control": snapshot(self.position.signals),
                "attitude_control": snapshot(self.attitude.signals),
            },
        )


class GeometricController(CascadedController):
    """Position PID and geometric attitude control with thrust and yaw limits.

    Notify allocation after each motor command to prevent integral windup.
    """

    output = "wrench"

    def __init__(
        self,
        config: Mapping | GeometricGains,
        mass_properties: MassProperties,
        gravity_w: np.ndarray,
        *,
        limits: FlightLimits | None = None,
    ):
        if isinstance(config, Mapping):
            config = self._read_legacy_config(config)
        elif isinstance(config, GeometricGains) and limits is not None:
            self.max_tilt_rad = limits.max_tilt_rad
            self.max_yaw_rate_rad_s = limits.max_yaw_rate_rad_s
            self.max_acceleration_m_s2 = limits.max_acceleration_m_s2
        else:
            raise ValueError("provide a control mapping or geometric gains with flight limits")

        for name in _GAIN_NAMES:
            gain = np.asarray(getattr(config, name), dtype=float)
            gain.setflags(write=False)
            setattr(self, name, gain)
        self._read_vehicle(mass_properties, gravity_w)

        position = PositionPID(
            self.position_kp,
            self.velocity_kd,
            self.position_ki,
            self.integral_limit_m_s,
            mass_kg=self.mass_kg,
            gravity_w=self.gravity_w,
            max_tilt_rad=self.max_tilt_rad,
            max_acceleration_m_s2=self.max_acceleration_m_s2,
        )
        super().__init__(
            position,
            self.mass_kg,
            self.max_yaw_rate_rad_s,
            self.inertia_com_b,
            self.attitude_kp,
            self.angular_rate_kd,
            config.derivative_tau_s,
        )

    def _read_legacy_config(self, config: Mapping) -> GeometricGains:
        """Direct construction also accepts zero tilt/yaw limits, unlike the flight planner."""
        names = _GAIN_NAMES
        missing = set(names).union(("max_tilt_rad", "max_yaw_rate_rad_s", "max_acceleration_m_s2")) - set(config)
        if missing:
            raise ValueError(f"missing control configuration: {', '.join(sorted(missing))}")
        self.max_tilt_rad = finite_scalar(config["max_tilt_rad"], "max_tilt_rad")
        if not 0 <= self.max_tilt_rad < np.pi / 2:
            raise ValueError("max_tilt_rad must satisfy 0 <= max_tilt_rad < pi/2")
        self.max_yaw_rate_rad_s = finite_scalar(config["max_yaw_rate_rad_s"], "max_yaw_rate_rad_s")
        if self.max_yaw_rate_rad_s < 0:
            raise ValueError("max_yaw_rate_rad_s must be nonnegative")
        self.max_acceleration_m_s2 = config["max_acceleration_m_s2"]
        if self.max_acceleration_m_s2 is not None:
            self.max_acceleration_m_s2 = finite_scalar(self.max_acceleration_m_s2, "max_acceleration_m_s2")
            if self.max_acceleration_m_s2 <= 0:
                raise ValueError("max_acceleration_m_s2 must be positive or None")
        return GeometricGains(
            derivative_tau_s=config.get("derivative_tau_s", 0.0), **{name: config[name] for name in names}
        )

    def _read_vehicle(self, mass_properties: MassProperties, gravity_w: np.ndarray) -> None:
        self.mass_kg = finite_scalar(mass_properties.mass_kg, "mass_kg")
        if self.mass_kg <= 0:
            raise ValueError("mass_kg must be positive")
        self.inertia_com_b = finite_array(mass_properties.inertia_com_b, (3, 3), "inertia_com_b")
        if not np.allclose(self.inertia_com_b, self.inertia_com_b.T, atol=1e-12, rtol=1e-9):
            raise ValueError("inertia_com_b must be symmetric")
        try:
            np.linalg.cholesky(self.inertia_com_b)
        except np.linalg.LinAlgError as exc:
            raise ValueError("inertia_com_b must be positive definite") from exc
        finite_array(mass_properties.com_b, (3,), "com_b")
        self.gravity_w = finite_array(gravity_w, (3,), "gravity_w")
        self.inertia_com_b.setflags(write=False)
        self.gravity_w.setflags(write=False)

    @property
    def integral_error_m_s(self) -> np.ndarray:
        return self.position.integral.copy()


@CONTROLLERS.register("geometric", params=GeometricGains)
def build_geometric(params: GeometricGains, *, vehicle: VehicleModel, limits: FlightLimits) -> GeometricController:
    """Position PID + Lee SO(3) attitude control with jerk/snap and full-inertia feedforward."""
    return GeometricController(params, vehicle.mass_properties, vehicle.gravity_w, limits=limits)
