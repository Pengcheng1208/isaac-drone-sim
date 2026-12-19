"""CPU rigid-body plant for fast controller/trajectory iteration without Isaac Sim.

This is NOT Isaac Sim, an ARL asset model, hardware calibration, or proof that
ARL will fly. It drives the real trajectory/controller/allocator/runtime stack
with instantaneous rotor speeds. The synthetic body has full inertia,
a displaced CoM, unequal thrust coefficients and a frictionless CoM support. The
support is a minimal contact fixture, not landing gear. No target
position/orientation/velocity is ever written into the plant while flying.
"""

from __future__ import annotations

from copy import deepcopy
from dataclasses import asdict, dataclass

import numpy as np

from isaac_drone.a_infrastructure.common.rotations import quaternion_to_matrix
from isaac_drone.a_infrastructure.common.types import MassProperties, VehicleState, Wrench
from isaac_drone.d_simulation.vehicle.parameters import (
    actual_motor_coefficients,
    limited_rotor_speeds,
    nominal_motor,
    thrust_to_motor_speeds,
)

ROTOR_NAMES = ("back_left_prop", "back_right_prop", "front_left_prop", "front_right_prop")


@dataclass(frozen=True)
class SyntheticPlantParameters:
    """Deterministic test values, deliberately asymmetric; not ARL measurements."""

    mass_kg: float = 1.24
    inertia_com_b_kg_m2: tuple = ((0.0080, 0.0007, -0.0004), (0.0007, 0.0090, 0.0003), (-0.0004, 0.0003, 0.0140))
    com_b_m: tuple = (0.006, -0.004, 0.002)
    rotor_positions_b_m: tuple = ((-0.1, 0.1, 0.0), (-0.1, -0.1, 0.0), (0.1, 0.1, 0.0), (0.1, -0.1, 0.0))
    thrust_coefficients_n_per_rps2: tuple = (1.1e-5, 1.3e-5, 1.6e-5, 1.8e-5)
    thrust_range_n: tuple = (0.1, 10.0)
    torque_to_thrust_ratio_m: float = 0.07
    com_support_height_m: float = 0.08  # CoM height above the ground when resting on the support


class SyntheticBackend:
    """Newton--Euler body whose only control input is the four motor RPS commands.

    Position/velocity are whole-body CoM world coordinates; the quaternion is
    body-to-world wxyz; angular rate and full inertia are body-frame. The floor
    applies only a vertical inelastic impulse at the CoM: no contact torque,
    friction, drag, ground effect or battery. These are limitations of this
    plant, not assumptions of the Isaac Lab backend.
    """

    # RK4 rotates the body wrench with the attitude of each stage, so the interval-average
    # specific force pairs with the midpoint attitude (see sensors.truth.StepTruth).
    specific_force_attitude_pairing = "midpoint"

    def __init__(self, config: dict, parameters: SyntheticPlantParameters | None = None):
        self.names = list(ROTOR_NAMES)
        self.config = deepcopy(config)
        self.parameters = parameters or SyntheticPlantParameters()
        p = self.parameters
        self.dt = config["simulation"]["dt"]
        self.gravity = np.asarray(config["simulation"]["gravity"], dtype=float)
        self.mass = MassProperties(p.mass_kg, np.array(p.inertia_com_b_kg_m2), np.array(p.com_b_m))
        self.inv_inertia = np.linalg.inv(self.mass.inertia_com_b)
        origins = np.array(p.rotor_positions_b_m)
        self.rotor_positions_b = origins.copy()
        axes = np.tile([0.0, 0.0, 1.0], (4, 1))
        reaction = p.torque_to_thrust_ratio_m * np.asarray(config["vehicle"]["rotor_directions"], dtype=float)
        moments = np.cross(origins - self.mass.com_b, axes) + reaction[:, None] * axes
        self.allocation_matrix_b = np.vstack((axes.T, moments.T))
        self.contact_floor_z = p.com_support_height_m
        self.reset()

    def ground_start_position(self, ground_z_m, clearance_m):
        self.contact_floor_z = ground_z_m + self.parameters.com_support_height_m
        initial = self.config["vehicle"]["initial_state"]
        root = np.asarray(initial["pos"], dtype=float).copy()
        rotation = quaternion_to_matrix(np.asarray(initial["quaternion_wxyz"]))
        root[2] = self.contact_floor_z + clearance_m - (rotation @ self.mass.com_b)[2]
        return root

    def reset(self, initial_position_w=None):
        self.kf = actual_motor_coefficients(self.config, self.nominal_motor_parameters()["nominal_kf"])
        initial = self.config["vehicle"]["initial_state"]
        root = np.asarray(initial["pos"] if initial_position_w is None else initial_position_w, dtype=float)
        quaternion = np.asarray(initial["quaternion_wxyz"], dtype=float)
        rotation = quaternion_to_matrix(quaternion)
        self.position = root + rotation @ self.mass.com_b
        angular_velocity_w = np.asarray(initial["ang_vel"], dtype=float)
        self.velocity = np.asarray(initial["lin_vel"], dtype=float) + np.cross(
            angular_velocity_w, rotation @ self.mass.com_b
        )
        self.quaternion = quaternion.copy()
        self.omega = rotation.T @ angular_velocity_w
        self.rps = np.array([initial["rps"][name] for name in self.names])
        self.external = Wrench.zero()
        self.submitted = Wrench.zero()
        self.has_submitted = False
        self.contact_impulse_n_s = 0.0
        self.motor_step_count = 0
        self.physics_step_count = 0

    def mass_properties(self):
        return self.mass

    def read_state(self, time_s):
        return VehicleState(
            time_s, self.position.copy(), self.quaternion.copy(), self.velocity.copy(), self.omega.copy()
        )

    def nominal_motor_parameters(self):
        # This fixture has a known asymmetric calibration before uncertainty is applied.
        return nominal_motor(self.parameters.thrust_coefficients_n_per_rps2, self.parameters.thrust_range_n)

    def motor_parameters(self):
        lower, upper = self.parameters.thrust_range_n
        return {
            "sampled_kf": self.kf.copy(),
            "rps_min": np.sqrt(lower / self.kf),
            "rps_max": np.sqrt(upper / self.kf),
            "thrust_min_n": np.full(4, float(lower)),
            "thrust_max_n": np.full(4, float(upper)),
            "current_rps": self.rps.copy(),
            "thruster_names": self.names.copy(),
        }

    def thrust_to_motor_speeds(self, thrust):
        params = self.nominal_motor_parameters()
        return thrust_to_motor_speeds(thrust, params["nominal_kf"], params["thrust_min_n"], params["thrust_max_n"])

    def apply_motor_speeds(self, targets, external):
        if self.motor_step_count != self.physics_step_count:
            raise RuntimeError("Motor input already prepared; advance physics once")
        self.rps = limited_rotor_speeds(targets, self.motor_parameters())
        self.external = external
        self.submitted = Wrench.from_vector(self.allocation_matrix_b @ self._applied_thrust() + external.vector)
        self.has_submitted = True
        self.motor_step_count += 1

    def _applied_thrust(self):
        return self.kf * self.rps**2

    def _derivative(self, packed):
        q, omega = packed[6:10], packed[10:13]
        # Intermediate RK4 stages need normalized quaternions for R only.
        rotation = quaternion_to_matrix(q / np.linalg.norm(q))
        force = rotation @ self.submitted.force_b
        angular_acceleration = self.inv_inertia @ (
            self.submitted.torque_b - np.cross(omega, self.mass.inertia_com_b @ omega)
        )
        qdot = 0.5 * np.r_[-q[1:] @ omega, q[0] * omega + np.cross(q[1:], omega)]
        return np.r_[packed[3:6], self.gravity + force / self.mass.mass_kg, qdot, angular_acceleration]

    def step(self):
        """Advance the rigid body by one physics step (RK4) under the submitted wrench."""
        if self.motor_step_count != self.physics_step_count + 1:
            raise RuntimeError("Prepare exactly one motor input before physics")
        y = np.r_[self.position, self.velocity, self.quaternion, self.omega]
        dt = self.dt
        k1 = self._derivative(y)
        k2 = self._derivative(y + 0.5 * dt * k1)
        k3 = self._derivative(y + 0.5 * dt * k2)
        k4 = self._derivative(y + dt * k3)
        y += dt * (k1 + 2 * k2 + 2 * k3 + k4) / 6
        if not np.isfinite(y).all():
            raise FloatingPointError("Synthetic plant diverged")
        self.position, self.velocity = y[:3].copy(), y[3:6].copy()
        self.quaternion, self.omega = y[6:10] / np.linalg.norm(y[6:10]), y[10:13].copy()
        self.contact_impulse_n_s = 0.0
        if self.position[2] < self.contact_floor_z:
            self.position[2] = self.contact_floor_z
            if self.velocity[2] < 0:
                self.contact_impulse_n_s = -self.mass.mass_kg * self.velocity[2]
                self.velocity[2] = 0.0
        self.physics_step_count += 1

    def telemetry(self):
        speed = self.rps.copy()
        applied = self._applied_thrust().copy()
        return {
            "motor_speed_rps": speed,
            "motor_thrust_coefficient_n_per_rps2": self.kf.copy(),
            "motor_speed_rpm": speed * 60,
            "motor_speed_rad_s": speed * 2 * np.pi,
            "commanded_thrust_n": applied.copy(),
            "applied_thrust_n": applied,
            "motor_wrench_b": self.allocation_matrix_b @ applied,
            "total_wrench_b": self.submitted.vector,
            "has_submitted_wrench": self.has_submitted,
            "motor_speed_source": "instantaneous_limited_rps",
            "linear_acceleration_source": "unavailable_in_synthetic_plant",
            "contact_impulse_n_s": self.contact_impulse_n_s,
        }

    def describe(self) -> dict:
        """Static plant description for run metadata."""
        return {
            "backend": "synthetic",
            "parameters": asdict(self.parameters),
            "allocation_matrix_b": self.allocation_matrix_b.tolist(),
            "mass_kg": self.mass.mass_kg,
            "com_b": self.mass.com_b.tolist(),
            "inertia_com_b": self.mass.inertia_com_b.tolist(),
            "limitations": [
                "synthetic mass/inertia/motor coefficients, not ARL data",
                "frictionless CoM contact support",
                "no CFD, ground effect or battery",
            ],
        }


class SyntheticDriver:
    """SimulationDriver for the synthetic plant: never paused, never closed externally."""

    def __init__(self, backend: SyntheticBackend):
        self.backend = backend

    def step(self) -> None:
        self.backend.step()

    def is_running(self) -> bool:
        return True

    def is_paused(self) -> bool:
        return False

    def idle(self) -> None:
        pass


def run_simulation(config: dict, *, figures: bool = True, log=print, log_root=None, hooks=(), directory_name=None):
    """Fly the configured mission once on the synthetic plant and record a standard run directory."""
    from isaac_drone.b_experiments.hooks import FiguresHook, MetricsHook, RunCardHook
    from isaac_drone.b_experiments.loop import MotionControlLoop
    from isaac_drone.b_experiments.runner import run_experiment

    config = deepcopy(config)
    if config["recording"]["enabled"]:
        raise ValueError("Video recording needs rendered cameras; use --backend isaaclab or disable recording")
    config["simulation"]["device"] = "cpu"
    backend = SyntheticBackend(config)
    loop = MotionControlLoop(config, backend)
    loop.reset()
    if loop.plan_summary():
        log(f"Trajectory plan: {loop.plan_summary()}")
    description = backend.describe()
    metadata = {
        "backend": description,
        "backend_kind": "synthetic",
        "state_source": "simulation_truth",
        "motor_model": "Instantaneous limited rotor speeds",
        **loop.run_metadata(),
        "limitations": description["limitations"],
    }
    hooks = [*hooks, MetricsHook(log), *([FiguresHook(log)] if figures else []), RunCardHook(log)]
    return run_experiment(
        loop,
        SyntheticDriver(backend),
        config,
        metadata=metadata,
        hooks=hooks,
        log_root=log_root,
        directory_name=directory_name,
        log=log,
    )
