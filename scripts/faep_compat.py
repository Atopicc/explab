"""Rebuild FAEP's stale path cache before cost-matrix construction."""

import sys
from pathlib import Path

source = Path(sys.argv[1]) / "faep_planner/active_perception/src/frontier_finder.cpp"
text = source.read_text()
anchor = "void FrontierFinder::updateFrontierCostMatrix()\n  {"
if "// EXPLAB cache rebuild" not in text:
    if text.count(anchor) != 1:
        raise ValueError("unexpected FAEP source revision")
    source.write_text(
        text.replace(
            anchor,
            anchor
            + """
    // EXPLAB cache rebuild. Never index a tour matrix with stale cluster rows.
    removed_ids_.clear();
    first_new_ftr_ = frontiers_.begin();
    for (auto &cluster : frontiers_) {
      cluster.costs_.clear();
      cluster.paths_.clear();
    }
""",
        )
    )
