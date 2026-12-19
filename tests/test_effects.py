"""Physics/frame checks for the external wrench models, with synthetic fixtures only."""

from __future__ import annotations

import numpy as np
import pytest

from isaac_drone.a_infrastructure.common.types import VehicleState
from isaac_drone.d_simulation.environment import (
    BodyDrag,
    EffectsPipeline,
    Gust,
    UniformGustWind,
    build_effects,
)

DISABLED = {
    "wind": {"enabled": False},
    "aerodynamic": {},
}


def state(*, time=0.0, position=(0, 0, 0), quat=(1, 0, 0, 0), velocity=(0, 0, 0), omega=(0, 0, 0)):
    return VehicleState(time, np.array(position), np.array(quat), np.array(velocity), np.array(omega))


def wind(velocity=(0, 0, 0)):
    return UniformGustWind(velocity)


def drag(*, linear=None, quadratic=(0, 0, 0), angular=None, point=(0, 0, 0)):
    return BodyDrag(
        linear_drag_b_kg_s=np.eye(3) if linear is None else linear,
        quadratic_drag_b_kg_m=quadratic,
        angular_linear_drag_b_nm_s=np.zeros((3, 3)) if angular is None else angular,
        center_of_pressure_b_m=point,
    )


class TestAerodynamics:
    def test_relative_wind_zero_when_vehicle_moves_with_air(self):
        result = drag(quadratic=(1, 2, 3)).evaluate(state(velocity=(2, -3, 1)), 0.01, wind((2, -3, 1)))
        np.testing.assert_allclose(result.vector, np.zeros(6), atol=1e-14)

    def test_rotated_world_wind_and_anisotropic_drag(self):
        half = np.sqrt(0.5)
        result = drag(linear=np.diag([2, 3, 4])).evaluate(state(quat=(half, 0, 0, half)), 0.01, wind((2, 0, 0)))
        # +world X is -body Y after a +90 degree yaw; force follows the wind.
        np.testing.assert_allclose(result.force_b, [0, -6, 0], atol=1e-12)

    def test_rotation_at_offset_point_produces_drag_and_lever_moment(self):
        result = drag(point=(1, 0, 0)).evaluate(state(omega=(0, 0, 2)), 0.01, wind())
        np.testing.assert_allclose(result.force_b, [0, -2, 0])
        np.testing.assert_allclose(result.torque_b, [0, 0, -2])

    def test_full_matrix_and_lever_arm_preserve_dissipation(self):
        d = np.array([[3, 1.0, 0], [-0.5, 2, 0.2], [0, 0.2, 4]])
        model = drag(linear=d, quadratic=(0.1, 0.2, 0.3), angular=np.eye(3), point=(0.7, -0.2, 0.3))
        rng = np.random.default_rng(62)
        for _ in range(20):
            velocity, omega = rng.normal(size=(2, 3))
            result = model.evaluate(state(velocity=velocity, omega=omega), 0.01, wind())
            assert result.force_b @ velocity + result.torque_b @ omega <= 1e-12

    def test_non_dissipative_or_unidentified_coefficients_rejected(self):
        with pytest.raises(ValueError, match="positive-semidefinite"):
            drag(linear=np.diag([-1, 1, 1]))
        with pytest.raises(ValueError, match="nonnegative"):
            drag(quadratic=(-1, 0, 0))
        with pytest.raises(ValueError, match="explicit WindField"):
            drag().evaluate(state(), 0.01)

    def test_shear_is_sampled_at_actual_aerodynamic_point(self):
        flow = UniformGustWind(
            (0, 0, 0), spatial_gradient_per_s=[[0, 0, 0], [2, 0, 0], [0, 0, 0]], reference_position_w_m=(0, 0, 0)
        )
        result = drag(point=(1, 0, 0)).evaluate(state(), 0.01, flow)
        np.testing.assert_allclose(result.force_b, [0, 2, 0])
        np.testing.assert_allclose(result.torque_b, [0, 0, 2])

    def test_smooth_gust_and_reproducible_turbulence_reset(self):
        gust = Gust(1, 2, np.array([4, 0, 0]))
        for time in [0, 1, 3, 4]:
            np.testing.assert_allclose(gust.velocity_w(time), [0, 0, 0])
        np.testing.assert_allclose(gust.velocity_w(2), [4, 0, 0])
        flow = UniformGustWind((0, 0, 0), turbulence_time_constant_s=[1, 2, 3], turbulence_std_w_m_s=[2, 2, 2])

        def run():
            flow.reset(314)
            values = []
            for time in [0, 0.1, 0.2]:
                flow.advance(time, 0.1)
                values.append(flow.velocity_w(np.zeros(3), time))
            return values

        np.testing.assert_array_equal(run(), run())
        with pytest.raises(ValueError, match="once"):
            flow.advance(0.2, 0.1)


class TestWindPipeline:
    def test_missing_parameters_or_half_a_pipeline_are_rejected(self):
        pipeline = build_effects(DISABLED)
        assert pipeline.wind is None and pipeline.drag is None
        np.testing.assert_array_equal(pipeline.evaluate(state(), 0.01).vector, np.zeros(6))
        with pytest.raises(ValueError, match="together"):
            EffectsPipeline(wind())
        with pytest.raises(ValueError, match="explicit linear_drag"):
            build_effects(
                {
                    "wind": {
                        "enabled": True,
                        "model": "uniform_gusts",
                        "gusts": [],
                        "velocity_w_m_s": [0, 0, 0],
                        "turbulence": {"enabled": False},
                    },
                    "aerodynamic": {},
                }
            )

    def test_single_wind_load_and_repeatable_reset(self):
        pipeline = EffectsPipeline(
            UniformGustWind([2, 0, 0], turbulence_time_constant_s=[1, 1, 1], turbulence_std_w_m_s=[0.1, 0, 0]),
            drag(point=(0, 0, 0.2)),
        )
        for _ in range(2):
            pipeline.reset(11)
            result = pipeline.evaluate(state(), 0.005)
            speed = pipeline.diagnostics(state())["wind_w_m_s"][0]
            np.testing.assert_allclose(result.vector, [speed, 0, 0, 0, 0.2 * speed, 0])
            if _ == 0:
                initial = result.vector
            else:
                np.testing.assert_array_equal(result.vector, initial)
            with pytest.raises(ValueError, match="once"):
                pipeline.evaluate(state(), 0.005)

    @pytest.mark.parametrize("bad_dt", [0, -1, float("nan"), float("inf"), True, None])
    def test_bad_step_rejected(self, bad_dt):
        with pytest.raises(ValueError):
            EffectsPipeline().evaluate(state(), bad_dt)


def test_configuration_typos_are_not_silently_ignored():
    with pytest.raises(ValueError, match="unsupported keys"):
        build_effects({**DISABLED, "wind": {"enabled": False, "velocty_w_m_s": [0, 0, 0]}})


@pytest.mark.parametrize(
    "bad_wind",
    [
        {"enabled": False, "turbulence": {"enabled": False, "stationary_stdev_w_m_s": None}},
        {"enabled": False, "turbulence": {"enabled": "false"}},
        {"enabled": False, "gusts": [{"start_time": 1}]},
        {"enabled": False, "gusts": "none"},
        {"enabled": False, "velocity_w_m_s": [True, 0, 0]},
        {"enabled": False, "velocity_w_m_s": ["0", 0, 0]},
    ],
)
def test_disabled_wind_still_checks_nested_schema_and_numeric_types(bad_wind):
    with pytest.raises(ValueError):
        build_effects({**DISABLED, "wind": bad_wind})


@pytest.mark.parametrize("key", ["disturbances", "ou_wrench", "rotor_wind"])
def test_retired_sources_are_rejected(key):
    with pytest.raises(ValueError, match="unsupported keys"):
        build_effects({**DISABLED, key: {}})
