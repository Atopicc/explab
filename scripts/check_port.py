"""Audit the generated planner sources against the upstream snapshots."""

import re
import subprocess
from pathlib import Path

root = Path(".deps")
for project, sha in [
    ("FALCON", "312eb4d32c6c7af1a482f94a0a204aa2bb150cca"),
    ("tare_planner", "44500592b86138257273e0cab264e6a847ccefc7"),
    ("FAEP", "5a59d0a04b527e2e93d0ac8c00111c74d6da288f"),
]:
    git = ["git", "-C", root / "research" / project]
    if subprocess.check_output(git + ["rev-parse", "HEAD"], text=True).strip() != sha:
        raise ValueError(project)
    subprocess.run(git + ["diff", "--exit-code", "HEAD", "--"], check=True)
    print(project, sha)

src = root / "ros2build/src"
solver = "falcon_planner/exploration_utils/src/sop_solver/solver.cpp"
if (src / "FALCON" / solver).read_bytes() != (
    root / "research/FALCON" / solver
).read_bytes():
    raise ValueError("FALCON solver differs from pinned source")
fsm = (
    src / "FAEP/faep_planner/exploration_manager/src/fast_exploration_fsm.cpp"
).read_text()
callback = fsm.split("void FastExplorationFSM::cmdCallback()", 1)[1].split("\n  }", 1)[
    0
]
if "lock_guard" not in callback or re.search(
    r"^\s*mtx_plan_\.unlock", callback, re.MULTILINE
):
    raise ValueError("FAEP command queue ownership")
print("FALCON solver and FAEP queue checks passed")
