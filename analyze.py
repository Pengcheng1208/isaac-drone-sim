"""Convenience entry point for python -m isaac_drone summarize."""

import sys

from isaac_drone.a_infrastructure.cli import main

if __name__ == "__main__":
    raise SystemExit(main(["summarize", *sys.argv[1:]]))
