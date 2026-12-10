"""Lối import tương thích cho costmap và A* sau khi tách package."""

import sys
from pathlib import Path

# Chạy qt_goal_sender.py trực tiếp từ gui/ vẫn tìm thấy package car_nav/.
_workspace = str(Path(__file__).resolve().parents[1])
if _workspace not in sys.path:
    sys.path.insert(1, _workspace)

from car_nav.planner.costmap import CONFIG, CostmapPlanner
from car_nav.planner.search import DIRECTIONS, angle_diff, segment_heading
