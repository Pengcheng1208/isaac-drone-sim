"""Run a batch of Isaac Lab experiments, or validate the grid with --dry-run."""

import sys

from isaac_drone.a_infrastructure.cli import main

if __name__ == "__main__":
    raise SystemExit(main(["sweep", *sys.argv[1:]]))
