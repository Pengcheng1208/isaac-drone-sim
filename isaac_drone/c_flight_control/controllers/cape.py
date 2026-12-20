"""Bindings for the four experimental position loops and three full-state variants."""

from dataclasses import dataclass

from isaac_drone.a_infrastructure.common.params import Vec3

from ..l2_position.rise import PositionRISE, RiseParams
from .base import CASCADED_KINDS, CONTROLLERS
from .cascaded import CascadedController
from .nmpc import Adaptive, FullStateNMPC, PositionNMPC, Prediction, Robust


@dataclass(frozen=True, kw_only=True)
class InnerGains:
    attitude_kp: Vec3
    angular_rate_kd: Vec3
    derivative_tau_s: float = 0.0

    def __post_init__(self):
        if self.derivative_tau_s < 0:
            raise ValueError("derivative_tau_s must be nonnegative")
        if min(*self.attitude_kp, *self.angular_rate_kd) < 0:
            raise ValueError("attitude gains must be nonnegative")


@dataclass(frozen=True)
class RiseCascade(RiseParams, InnerGains):
    def __post_init__(self):
        RiseParams.__post_init__(self)
        InnerGains.__post_init__(self)


@dataclass(frozen=True)
class NominalCascade(Prediction, InnerGains):
    def __post_init__(self):
        Prediction.__post_init__(self)
        InnerGains.__post_init__(self)


@dataclass(frozen=True)
class AdaptiveCascade(Adaptive, InnerGains):
    def __post_init__(self):
        Adaptive.__post_init__(self)
        InnerGains.__post_init__(self)


@dataclass(frozen=True)
class RobustCascade(Robust, InnerGains):
    def __post_init__(self):
        Robust.__post_init__(self)
        InnerGains.__post_init__(self)


def build_cascade(params, *, vehicle, limits):
    position = PositionRISE if isinstance(params, RiseParams) else PositionNMPC
    body = vehicle.mass_properties
    return CascadedController(
        position(params, vehicle, limits),
        body.mass_kg,
        limits.max_yaw_rate_rad_s,
        body.inertia_com_b,
        params.attitude_kp,
        params.angular_rate_kd,
        params.derivative_tau_s,
    )


CONTROLLERS.register(CASCADED_KINDS["rise"], params=RiseCascade, description="RISE-inspired + geometric")(build_cascade)
for method, outer, full in (
    ("nominal_nmpc", NominalCascade, Prediction),
    ("adaptive_nmpc", AdaptiveCascade, Adaptive),
    ("robust_nmpc", RobustCascade, Robust),
):
    CONTROLLERS.register(CASCADED_KINDS[method], params=outer, description=f"{method} + geometric")(build_cascade)
    CONTROLLERS.register(method, params=full, description=f"{method} direct rotor thrust")(FullStateNMPC)
