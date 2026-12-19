"""Convenience entry point for python -m isaac_drone export."""

import sys

from isaac_drone.a_infrastructure.cli import main

if __name__ == "__main__":
    raise SystemExit(main(["export", *sys.argv[1:]]))
