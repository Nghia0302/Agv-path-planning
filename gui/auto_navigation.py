"""Lối import tương thích cho GUI và công cụ điều hướng hiện có."""

import sys
from pathlib import Path

# Qt vẫn có thể khởi chạy trực tiếp bằng python3 gui/qt_goal_sender.py.
_workspace = str(Path(__file__).resolve().parents[1])
if _workspace not in sys.path:
    sys.path.insert(1, _workspace)

from car_nav.localization import PoseDataDelayed, yaw
from car_nav.csv_log import REPLAN_COLUMNS, STOP_COLUMNS, TELEMETRY_COLUMNS
from car_nav.node import MAP_QOS, AutoNavigation
from car_nav.planner.clearance import body_limits, footprint_cell_gap, point_body_gap, turn_samples, wrap
from car_nav.planner.costmap import CONFIG, CostmapPlanner
from car_nav.planner.grid import AutoPlan, FootprintBlocked, MapGrid
from car_nav.recovery import Recovery
from car_nav.route_preview import PendingPlan
from car_nav.safety import ObstacleStop
from car_nav.settings import (
    ARRIVAL_M,
    BRAKE_LEAD_M,
    CONTINUOUS_COAST,
    CONTINUOUS_HANDOFF,
    CONTINUOUS_START,
    FOOTPRINT_PADDING_M,
    FORWARD_APPROACH_PWM,
    FORWARD_COAST_S,
    FORWARD_PWM,
    FRONT_M,
    HEADING_CONFIG,
    HEADING_CORRECTION,
    HEADING_LIMIT,
    LEFT_M,
    MAX_CROSS_TRACK_M,
    MAX_HEADING_CORRECTIONS,
    MAX_REPLANS,
    MIN_PROGRESS_BETWEEN_CORRECTIONS_M,
    NARROW_MARGIN_M,
    NARROW_PWM,
    NARROW_TURN_TOL,
    PIVOT_PWM,
    PIVOT_TRIM_PWM,
    POSE_POLL_S,
    POSE_STALE_S,
    PREVIEW_TF_WAIT_S,
    REAR_M,
    REPLAN_COOLDOWN_S,
    REPLAN_MIN_PROGRESS_M,
    REPLAN_WAIT_S,
    RIGHT_M,
    ROUTE_CONFIG,
    ROUTE_MIN_CLEARANCE_M,
    SAMPLE_STALE_S,
    START_DRIFT_M,
    TURN_CLEARANCE_M,
    TURN_MAP_TOL,
    TURN_MAX_SAMPLE_AGE_S,
    TURN_MAX_TRIMS,
    TURN_SAFETY_LOOKAHEAD_S,
    TURN_STEP_RAD,
    TURN_TOL,
    WORKSPACE,
)
