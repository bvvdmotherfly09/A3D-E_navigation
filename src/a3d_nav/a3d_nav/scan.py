"""In-place 360 deg "scan" action, owned by the navigation node.

Why this exists
---------------
The A3D free-space field only sees what the lidar has covered so far.  With a
single forward-facing first frame the 15 m local map has holes in the rear and
the side, which is exactly where the A3D-E virtual points are sampled from.
A full turn in place fills the ring before the planner has to commit to a
direction.

This replaces the old ``lower_bridge`` action sequence (``L,90`` x 4), which
depended on a DONE handshake that could report success after a timeout.

The controller is deliberately ROS-free so it can be unit tested.
"""
from __future__ import annotations

import math
from dataclasses import dataclass


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class ScanParams:
    enabled: bool = True
    rate: float = 0.6             # [rad/s] turn rate while scanning
    angle_deg: float = 360.0      # how far to turn
    timeout: float = 45.0         # [s] give up if the chassis cannot rotate
    before_escape: bool = True    # scan before every ESCAPE entry / restart


class ScanController:
    """Accumulate IMU yaw while commanding a constant turn in place."""

    def __init__(self, params: ScanParams | None = None) -> None:
        self.params = params or ScanParams()
        self.active = False
        self.reason = ''
        self.result = ''
        self.accum = 0.0
        self._start = 0.0
        self._last_yaw = 0.0

    # ------------------------------------------------------------------ api
    def begin(self, yaw: float, now: float, reason: str = 'scan') -> None:
        self.active = True
        self.reason = reason
        self.result = ''
        self.accum = 0.0
        self._start = float(now)
        self._last_yaw = float(yaw)

    def update(self, yaw: float, now: float) -> str:
        """Feed the current yaw/time; returns 'running' or 'done'."""
        if not self.active:
            return 'done'
        d = wrap_angle(float(yaw) - self._last_yaw)
        # a scan always turns one way; ignore a spurious sign flip from noise
        if d * math.copysign(1.0, self.params.rate) > -math.radians(2.0):
            self.accum += d
        self._last_yaw = float(yaw)
        if abs(self.accum) >= math.radians(abs(self.params.angle_deg)):
            self.result = 'angle'
            return 'done'
        if now - self._start >= self.params.timeout:
            self.result = 'timeout'
            return 'done'
        return 'running'

    def finish(self, now: float) -> float:
        """Close the scan and return how long it took [s]."""
        dur = max(0.0, float(now) - self._start)
        self.active = False
        return dur

    @property
    def progress_deg(self) -> float:
        return math.degrees(abs(self.accum))

    @property
    def rate(self) -> float:
        return float(self.params.rate)
