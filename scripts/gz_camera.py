"""Private Gazebo transport server. Reads simulated camera poses over stdin."""

import json
import queue
import sys

import numpy as np
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.camera_info_pb2 import CameraInfo
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node

node = Node()
images = queue.Queue()
calibrations = queue.Queue()
node.subscribe(Image, "/explab/depth", images.put)
node.subscribe(CameraInfo, "/explab/camera_info", calibrations.put)
camera = calibrations.get(timeout=30)
fx, _, cx, _, fy, cy, *_ = camera.intrinsics.k
# FLU positive y points left and positive z up.
x = np.rint(cx - fx * np.linspace(-1.3, 1.3, 17)).astype(int)
y = np.rint(cy - fy * np.linspace(-0.9, 0.9, 9)).astype(int)
if min(x) < 0 or max(x) >= camera.width or min(y) < 0 or max(y) >= camera.height:
    raise ValueError("camera FOV too small")
for line in sys.stdin:
    p, yaw = json.loads(line)
    req = Pose(name="calibration")
    req.position.x, req.position.y, req.position.z = p
    req.orientation.z = np.sin(yaw / 2)
    req.orientation.w = np.cos(yaw / 2)
    success, result = node.request("/world/explab/set_pose", req, Pose, Boolean, 3000)
    if not success or not result.data:
        raise RuntimeError("Gazebo pose service failed")
    while not images.empty():
        images.get_nowait()
    # Allow one rendering frame for the asynchronous scene update.
    images.get(timeout=4)
    img = images.get(timeout=4)
    if img.step != img.width * 4:
        raise ValueError("expected float depth")
    z = np.frombuffer(img.data, "<f4").reshape(img.height, img.width)[np.ix_(y, x)]
    stamp = img.header.stamp
    ranges = z * np.sqrt(1 + ((x - cx) / fx) ** 2 + ((y[:, None] - cy) / fy) ** 2)
    print(
        json.dumps(
            [
                stamp.sec * 10**9 + stamp.nsec,
                np.nan_to_num(ranges, nan=-1, posinf=-1, neginf=-1).ravel().tolist(),
            ]
        ),
        flush=True,
    )
