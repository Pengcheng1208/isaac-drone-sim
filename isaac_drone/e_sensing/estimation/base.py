"""State-estimation boundary of the control loop: modes, estimator kinds and the estimator contract.

``estimation.mode`` selects what the controller sees:

- ``truth``: the backend truth, as before this package existed (default);
- ``shadow``: the estimator runs on the sensor readings and is recorded, the
  controller still flies on truth (debugging);
- ``closed_loop``: the controller flies on the estimate.

Sensor fusion is pending. Tests install a truth passthrough locally to verify
feedback timing and recording without exposing it as a flight option.
"""

from __future__ import annotations

from collections.abc import Mapping
from typing import Protocol

from isaac_drone.a_infrastructure.common.types import VehicleState

ESTIMATION_MODES = ("truth", "shadow", "closed_loop")


class Estimator(Protocol):
    """A filter fed once per completed physics step; queried for the state at the loop time.

    ``update`` receives the ``SensorSuite`` readings of the step just finished
    (each entry a reading mapping or None) and must only use them. ``read_state``
    is query-only and must return the estimate at exactly ``time_s``; the
    controller requires strictly increasing time stamps. ``diagnostics`` returns
    JSON-ready values for the record: at least ``covariance_diag`` (list or None)
    and ``nis`` (mapping or None).
    """

    kind: str

    def reset(self) -> None: ...

    def update(self, readings: Mapping | None) -> None: ...

    def read_state(self, time_s: float) -> VehicleState: ...

    def diagnostics(self) -> dict: ...
