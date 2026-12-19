"""Convenience entry point for python -m isaac_drone run."""

import sys

from isaac_drone.a_infrastructure.cli import main

if __name__ == "__main__":
    raise SystemExit(main(["run", *sys.argv[1:]]))
