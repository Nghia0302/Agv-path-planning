"""Thông số AUTO lấy từ cấu hình hiện có và các giá trị dùng chung."""

import math
from pathlib import Path
import tomllib

from .planner.costmap import CONFIG


WORKSPACE = Path(__file__).resolve().parents[1]
FOOTPRINT_PADDING_M = CONFIG['FOOTPRINT_PADDING_M']
FRONT_M, REAR_M, LEFT_M, RIGHT_M = (
    CONFIG[key] + FOOTPRINT_PADDING_M for key in ('FRONT_M', 'REAR_M', 'LEFT_M', 'RIGHT_M')
)
TURN_CLEARANCE_M = math.hypot(max(FRONT_M, REAR_M), max(LEFT_M, RIGHT_M))
MAX_CROSS_TRACK_M = 0.10
ARRIVAL_M = 0.08
BRAKE_LEAD_M = 0.04
START_DRIFT_M = 0.04
POSE_STALE_S = 1.0
PREVIEW_TF_WAIT_S = 3.0
POSE_POLL_S = 0.065
SAMPLE_STALE_S = 0.8
with (WORKSPACE / 'config/navigation' / 'auto_heading_config.toml').open('rb') as config_file:
    HEADING_CONFIG = tomllib.load(config_file)

HEADING_CORRECTION = math.radians(HEADING_CONFIG.get('HEADING_CORRECTION_DEG', 6.0))
HEADING_LIMIT = math.radians(HEADING_CONFIG.get('HEADING_LIMIT_DEG', 10.0))
with (WORKSPACE / 'config/navigation' / 'auto_route_config.toml').open('rb') as config_file:
    ROUTE_CONFIG = tomllib.load(config_file)
ROUTE_MIN_CLEARANCE_M = ROUTE_CONFIG['ROUTE_MIN_CLEARANCE_M']
MAX_REPLANS = ROUTE_CONFIG['MAX_REPLANS']
REPLAN_WAIT_S = ROUTE_CONFIG['REPLAN_WAIT_S']
REPLAN_COOLDOWN_S = ROUTE_CONFIG['REPLAN_COOLDOWN_S']
REPLAN_MIN_PROGRESS_M = ROUTE_CONFIG['REPLAN_MIN_PROGRESS_M']

TURN_TOL = math.radians(HEADING_CONFIG['TURN_TOL_DEG'])
NARROW_TURN_TOL = math.radians(HEADING_CONFIG['NARROW_TURN_TOL_DEG'])
TURN_MAP_TOL = math.radians(10)
TURN_MAX_TRIMS = HEADING_CONFIG['TURN_MAX_TRIMS']
CONTINUOUS_START = math.radians(HEADING_CONFIG['CONTINUOUS_START_DEG'])
CONTINUOUS_COAST = math.radians(HEADING_CONFIG['CONTINUOUS_COAST_DEG'])
CONTINUOUS_HANDOFF = math.radians(HEADING_CONFIG['CONTINUOUS_HANDOFF_DEG'])
TURN_SAFETY_LOOKAHEAD_S = 0.30  # Giữ dự báo khoảng xoay cho kiểm tra footprint/LiDAR.
TURN_MAX_SAMPLE_AGE_S = 0.40
PIVOT_TRIM_PWM = HEADING_CONFIG['PIVOT_TRIM_PWM']
PIVOT_PWM = HEADING_CONFIG['PIVOT_PWM']
MIN_PROGRESS_BETWEEN_CORRECTIONS_M = 0.15
MAX_HEADING_CORRECTIONS = 4
NARROW_MARGIN_M = 0.06
NARROW_PWM = 18
TURN_STEP_RAD = math.radians(2)
FORWARD_PWM = 25
FORWARD_APPROACH_PWM = 20
FORWARD_COAST_S = 0.12

if not (type(PIVOT_TRIM_PWM) is int and 10 <= PIVOT_TRIM_PWM <= 40
        and type(PIVOT_PWM) is int and 10 <= PIVOT_PWM <= 40
        and type(TURN_MAX_TRIMS) is int and TURN_MAX_TRIMS > 0
        and 0 < HEADING_CONFIG['TRIM_MIN_MS'] <= HEADING_CONFIG['TRIM_MAX_MS'] <= 200
        and 0 < HEADING_CONFIG['GAIN_DEG_PER_MS'] < math.inf
        and 0 < NARROW_TURN_TOL <= TURN_TOL < HEADING_CORRECTION < HEADING_LIMIT < math.pi
        and 0 < CONTINUOUS_COAST < CONTINUOUS_START
        and 0 < CONTINUOUS_HANDOFF < CONTINUOUS_START):
    raise ValueError('Thông số căn hướng nằm ngoài giới hạn trong auto_heading_config.toml.')

if not (0 < ROUTE_MIN_CLEARANCE_M < math.inf
        and type(MAX_REPLANS) is int and 0 <= MAX_REPLANS <= 3
        and 0 < REPLAN_COOLDOWN_S <= REPLAN_WAIT_S <= 3.0
        and 0.15 <= REPLAN_MIN_PROGRESS_M < math.inf):
    raise ValueError('Thông số khoảng hở hoặc replan nằm ngoài giới hạn trong auto_route_config.toml.')
