"""Simulation-independent motion control and constrained thrust allocation.

Importing this package registers the built-in controller (``geometric``) in ``CONTROLLERS``.
"""

from isaac_drone.vehicle.allocation import AllocationResult, BoundedAllocator

from .base import (
    CONTROLLERS,
    Controller,
    ControllerDiagnostics,
    FlightLimits,
    VehicleModel,
    build_controller,
    normalize_controller,
)
from .cascaded.controller import GeometricController, GeometricGains

__all__ = [
    "CONTROLLERS",
    "AllocationResult",
    "BoundedAllocator",
    "Controller",
    "ControllerDiagnostics",
    "FlightLimits",
    "GeometricController",
    "GeometricGains",
    "VehicleModel",
    "build_controller",
    "normalize_controller",
]
