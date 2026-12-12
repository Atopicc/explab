from dataclasses import dataclass

import numpy as np


@dataclass
class Pose:
    position_m: np.ndarray
    quat_xyzw: np.ndarray
    stamp_ns: int
    frame_id: str = "enu"


@dataclass
class RobotState:
    pose: Pose
    linear: np.ndarray | None = None
    angular: np.ndarray | None = None


@dataclass
class RangeScan:
    origins: np.ndarray
    directions: np.ndarray
    ranges_m: np.ndarray
    hit: np.ndarray
    valid: np.ndarray
    stamp_ns: int
    max_range: float
    frame_id: str = "enu"

    def points(self):
        ok = self.hit & self.valid & np.isfinite(self.ranges_m)
        return self.origins[ok] + self.directions[ok] * self.ranges_m[ok, None]


@dataclass
class PointCloud:
    xyz: np.ndarray
    stamp_ns: int
    frame_id: str = "enu"


@dataclass
class Observation:
    state: RobotState
    scan: RangeScan | None = None
    cloud: PointCloud | None = None


@dataclass
class VelocityCommand:
    linear_enu_mps: np.ndarray
    yaw_rate_radps: float = 0.0


@dataclass
class Waypoint:
    position_enu_m: np.ndarray
    yaw: float | None = None
    tolerance: float = 0.1


@dataclass
class Transition:
    observation: Observation
    elapsed: float
    terminated: bool
    truncated: bool
    reason: str
