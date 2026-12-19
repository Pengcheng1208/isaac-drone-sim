"""Simulation-independent motion control and constrained thrust allocation.

Importing this package registers the built-in cascaded and full-state controllers in ``CONTROLLERS``.
"""

from isaac_drone.c_flight_control.l4_allocation.allocator import AllocationResult, BoundedAllocator

from . import cape as cape
from .base import (
    CONTROLLERS,
    Controller,
    ControllerDiagnostics,
    FlightLimits,
    VehicleModel,
    build_controller,
    normalize_controller,
)
from .cascaded import GeometricController, GeometricGains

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
