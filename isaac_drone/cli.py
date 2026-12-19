"""Compatibility entry point for scripts using isaac_drone.cli."""

from .a_infrastructure.cli import build_parser, configure, main

__all__ = ["build_parser", "configure", "main"]
