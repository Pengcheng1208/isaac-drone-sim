"""ARL-Robot-1 flight software. Importing this package does not start Isaac Sim."""

import sys

from .a_infrastructure import legacy_sim as sim

# V5 viewer scripts use "from isaac_drone.sim.isaaclab import app".
sys.modules[__name__ + ".sim"] = sim

__version__ = "0.3.0"
