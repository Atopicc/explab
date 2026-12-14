"""Adapt the authors' 2D policy to an observed horizontal slice of X500 depth."""

import hashlib
import sys
from pathlib import Path

import numpy as np
from explab import VelocityCommand
from explab_framework.sim import clip
from scipy.ndimage import binary_dilation


class Ariadne:
    def __init__(self, seed, checkpoint=None, out=None):
        import torch

        from scripts.topology_sources import SOURCES, stage

        if checkpoint is None:
            root = Path(".deps/research").resolve()
            checkpoint = root / "ARiADNE-ROS-Planner/src/scripts/model/checkpoint.pth"
            digest = hashlib.sha256(checkpoint.read_bytes()).hexdigest()
            if (
                digest
                != "faf89aa18de06f1d6fc8541463516bc1517c0b3544a61bf0a711f300b937bcc0"
            ):
                raise ValueError("unexpected checkpoint")
            source = root / "ariadne-local"
            weights = torch.load(checkpoint, map_location="cpu", weights_only=True)[
                "policy_model"
            ]
        else:
            state = torch.load(checkpoint, map_location="cpu", weights_only=True)
            method = state["method"]
            if (
                method not in ("ariadne", "large")
                or state["revision"] != SOURCES[method][1]
            ):
                raise ValueError("Expected matching single-agent graph checkpoint")
            source, _ = stage(method, out)
            weights = {
                k.removeprefix("actor."): v
                for k, v in state["network"].items()
                if k.startswith("actor.")
            }
            self.provenance = {
                "method": method,
                "revision": state["revision"],
                "checkpoint_sha256": hashlib.sha256(
                    checkpoint.read_bytes()
                ).hexdigest(),
            }
        sys.path.insert(0, str(source))
        from agent import Agent
        from model import PolicyNet
        from parameter import EMBEDDING_DIM, NODE_INPUT_DIM
        from utils import MapInfo

        torch.manual_seed(seed)
        torch.set_num_threads(1)
        model = PolicyNet(NODE_INPUT_DIM, EMBEDDING_DIM)
        model.load_state_dict(weights, strict=True)
        self.robot = Agent(model.eval())
        self.start = np.array([1.0, 2.0])
        self.center = 100
        self.grid = np.full((401, 301), 127, np.uint8)
        self.info = MapInfo(self.grid.copy(), -40.0, -40.0, 0.4)
        self.node = np.zeros(2)
        self.decisions = 0
        self.grid[96:105, 96:105] = 255

    def set_office_origin(self, start):
        self.start = np.asarray(start)
        self.center = 450
        self.grid = np.full((901, 901), 127, np.uint8)
        self.grid[446:455, 446:455] = 255
        self.info = type(self.info)(self.grid.copy(), -180.0, -180.0, 0.4)

    def cells(self, xy):
        # 4 policy metres per simulated metre. 0.4 / 4 = 0.1 m per cell.
        return tuple(
            (self.center + np.rint((xy - self.start) * 10).astype(int)).T[::-1]
        )

    def __call__(self, obs):
        p = obs.state.pose.position_m
        s = obs.scan
        points = (
            s.origins[:, None]
            + s.directions[:, None] * np.linspace(0, s.ranges_m, 64).T[:, :, None]
        )
        keep = s.valid[:, None] & (abs(points[:, :, 2] - 1.5) < 0.35)
        cells = self.cells(points[keep, :2])
        self.grid[cells] = np.where(self.grid[cells] == 1, 1, 255)
        hits = s.points()
        self.grid[self.cells(hits[abs(hits[:, 2] - 1.5) < 0.35, :2])] = 1
        self.info.map[:] = self.grid
        self.info.map[binary_dilation(self.grid == 1, iterations=4)] = 1
        delta = self.node / 4 + self.start - p[:2]
        if np.linalg.norm(delta) < 0.19:
            self.robot.update_planning_state(self.info, self.node)
            if len(self.robot.neighbor_indices) > 1:
                self.node, _ = self.robot.select_next_waypoint(
                    self.robot.get_observation()
                )
                self.decisions += 1
                delta = self.node / 4 + self.start - p[:2]
        velocity = clip(np.r_[delta, 1.5 - p[2]], 0.48)
        return VelocityCommand(velocity, 1.0)
