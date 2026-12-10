"""Orthogonal AUTO navigation owned by the Qt application."""

from concurrent.futures import CancelledError, Future, ThreadPoolExecutor
from copy import copy
import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path
from secrets import token_hex
from threading import Event, Thread
from time import monotonic, perf_counter
import tomllib

import numpy as np
from scipy.ndimage import distance_transform_edt
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path as RosPath
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from costmap_planner import CONFIG, CostmapPlanner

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
MAP_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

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


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw(rotation):
    return math.atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                      1 - 2 * (rotation.y ** 2 + rotation.z ** 2))


def body_limits(extra=0.0):
    return FRONT_M + extra, REAR_M + extra, LEFT_M + extra, RIGHT_M + extra


class PoseDataDelayed(ValueError):
    """Một luồng định vị thiếu mẫu mới. Pose cũ mất hiệu lực ngay."""


# Giữ các cột telemetry cũ ở nguyên vị trí. Các cột dừng để trống ở mẫu thường.
TELEMETRY_COLUMNS = (
    'elapsed_s', 'segment', 'phase', 'x_m', 'y_m', 'map_yaw_deg',
    'target_heading_deg', 'imu_yaw_deg', 'encoder_left_ticks', 'encoder_right_ticks',
    'pwm_left_pct', 'pwm_right_pct', 'heading_hold', 'cross_track_m', 'turn_error_deg',
    'imu_rate_deg_s', 'trim_pwm_pct', 'trim_pulse_ms', 'trim_improvement_deg', 'imu_telemetry_age_s',
)

STOP_COLUMNS = (
    'stop_source', 'stop_reason', 'stop_cell_x_m', 'stop_cell_y_m', 'stop_cell_kind',
    'stop_lidar_range_m', 'body_gap_m', 'static_footprint_gap_m',
    'forecast_gap_without_turn_padding_m', 'forecast_footprint_gap_m',
    'forward_distance_m', 'brake_estimate_m', 'forward_probe_m', 'pose_age_s',
    'rotation_lookahead_deg', 'rotation_sample_offset_deg', 'rotation_sample_padding_m',
)


REPLAN_COLUMNS = ('replan_attempt', 'replan_event', 'replan_detail')


class ObstacleStop(ValueError):
    def __init__(self, message, source, contact, *, kind=None, laser_range=None,
                 rotation_offset=0.0, rotation_padding=0.0):
        super().__init__(message)
        self.source, self.contact = source, contact
        self.kind, self.laser_range = kind, laser_range
        self.rotation_offset, self.rotation_padding = rotation_offset, rotation_padding
        self.forward_distance = self.brake_estimate = self.forward_probe = self.rotation_lookahead = 0.0


class FootprintBlocked(ValueError):
    def __init__(self, point, reason):
        self.blocking_point = point
        description = f'ô {reason} ({point[0]:+.2f}, {point[1]:+.2f})' if point else reason
        super().__init__(f'Thân xe đang chạm {description}. Kiểm tra map hoặc vị trí xe.')


def turn_samples(delta):
    count = max(1, math.ceil(abs(delta) / TURN_STEP_RAD))
    step = delta / count
    # Bound the motion of the furthest point between a sample and its nearest
    # checked angle, so that rotating between samples is checked too.
    padding = TURN_CLEARANCE_M * abs(step) / 2
    return [i * step for i in range(count + 1)], padding


def point_body_gap(point, bounds):
    x, y = point
    front, rear, left, right = bounds
    return math.hypot(max(0.0, x - front, -rear - x), max(0.0, y - left, -right - y))


def footprint_cell_gap(position, heading, bounds, cell, resolution):
    """Khoảng cách Euclid từ cạnh footprint đến cạnh ô map; chạm/giao nhau cho 0 m."""
    front, rear, left, right = bounds
    c, s = math.cos(heading), math.sin(heading)
    dx, dy = cell[0] - position[0], cell[1] - position[1]
    half = resolution / 2
    square = tuple((x, y) for x in (-half, half) for y in (-half, half))
    body_from_cell = tuple((x*c - y*s - dx, x*s + y*c - dy)
                           for x in (-rear, front) for y in (-right, left))
    cell_in_body = tuple(((dx + x)*c + (dy + y)*s, -(dx + x)*s + (dy + y)*c)
                         for x, y in square)
    bx, by = zip(*body_from_cell)
    cu, cv = zip(*cell_in_body)
    if (min(bx) <= half and max(bx) >= -half and min(by) <= half and max(by) >= -half
            and min(cu) <= front and max(cu) >= -rear and min(cv) <= left and max(cv) >= -right):
        return 0.0
    # Hai hình chữ nhật rời nhau: khoảng cách ngắn nhất là từ một đỉnh tới hình kia.
    return min(*(point_body_gap(vertex, bounds) for vertex in cell_in_body),
               *(point_body_gap(vertex, (half,)*4) for vertex in body_from_cell))


@dataclass
class AutoPlan:
    points: list
    clearances: tuple
    searches: int
    elapsed_ms: float


class MapGrid(CostmapPlanner):
    required_edge_clearance = 0.0  # Chỉ đổi trên bản sao dùng cho lượt A* nghiêm ngặt.

    def __init__(self, message):
        info = message.info
        self.width, self.height, self.resolution = info.width, info.height, info.resolution
        self.x, self.y = info.origin.position.x, info.origin.position.y  # Gốc lưới theo mét. hàng tăng theo +y.
        q = info.origin.orientation
        if (message.header.frame_id != 'map' or max(abs(q.x), abs(q.y), abs(q.z)) > 1e-6
                or abs(abs(q.w) - 1) > 1e-6):
            raise ValueError('Cần bản đồ /map có lưới cùng trục với frame map.')
        data = message.data
        if (not self.width or not self.height or not math.isfinite(self.resolution)
                or self.resolution <= 0 or not all(map(math.isfinite, (self.x, self.y)))
                or len(data) != self.width * self.height):
            raise ValueError('/map không có lưới hợp lệ.')

        super().__init__(np.asarray(data).reshape(self.height, self.width), self.resolution,
                         (self.x, self.y))
        # Kiểm tra thân xe khi thực thi. LiDAR live vẫn kiểm tra các điểm
        # vật cản lẻ đã được lọc khỏi costmap SLAM.
        self.blocked = self.obstacles | (self.unknown & (self.config['UNKNOWN_MODE'] == 'blocked'))
        self.body_clearance = self.distance_to(self.blocked)
        raw_obstacles = self.raw >= self.config['OCCUPIED_THRESHOLD']
        self.raw_obstacle_distance = (distance_transform_edt(~raw_obstacles, sampling=self.resolution)
                                      if raw_obstacles.any() else None)

    def scan_residual(self, points, pose):
        # Đo độ khớp với map gốc, độc lập với lớp lọc dùng cho A*.
        if self.raw_obstacle_distance is None or len(points) < self.config['MIN_SCAN_MAP_POINTS']:
            return None
        x, y, angle = pose
        cosine, sine = math.cos(angle), math.sin(angle)
        errors = []
        for px, py in points:
            world = (x + cosine * px - sine * py, y + sine * px + cosine * py)
            if self.contains(world):
                errors.append(min(0.50, float(self.raw_obstacle_distance[self.cell(world)])))
            else:
                errors.append(0.50)
        return sum(errors) / len(errors)

    def clear_disk(self, point, radius):
        if not self.contains(point):
            return False
        cell = self.cell(point)
        return self.body_clearance[cell] > (
            radius + math.dist(point, self.center(cell)) + self.resolution / math.sqrt(2))

    def footprint_collision(self, point, heading, distance=0.0, extra=0.0):
        """Ô đụng hình chữ nhật của xe, hoặc hình quét khi tiến theo heading."""
        front, rear, left, right = body_limits(extra)
        front += distance
        if self.clear_disk(point, math.hypot(max(front, rear), max(left, right))):
            return None
        x, y = point
        cosine, sine = math.cos(heading), math.sin(heading)
        corners = [(x + u*cosine - v*sine, y + u*sine + v*cosine)
                   for u in (-rear, front) for v in (-right, left)]
        xs, ys = zip(*corners)
        xmin, xmax, ymin, ymax = min(xs), max(xs), min(ys), max(ys)
        if not self.contains((xmin, ymin)) or not self.contains((xmax, ymax)):
            return None, 'ngoài map'

        # Cắt các ô theo hộp bao toàn cục, sau đó thử hai trục của thân xe.
        step = self.resolution
        r0 = max(0, math.ceil((ymin - self.y) / step) - 1)
        c0 = max(0, math.ceil((xmin - self.x) / step) - 1)
        r1, c1 = self.cell((xmax, ymax))
        rows, cols = np.nonzero(self.blocked[r0:r1 + 1, c0:c1 + 1])
        if not rows.size:
            return None
        rows += r0
        cols += c0
        dx = self.x + (cols + 0.5) * step - x
        dy = self.y + (rows + 0.5) * step - y
        u, v = dx*cosine + dy*sine, -dx*sine + dy*cosine
        half = (abs(cosine) + abs(sine)) * step / 2
        overlaps = (-rear-half <= u) & (u <= front+half) & (-right-half <= v) & (v <= left+half)
        if not overlaps.any():
            return None
        candidates = np.flatnonzero(overlaps)
        index = candidates[np.argmin(dx[candidates] ** 2 + dy[candidates] ** 2)]
        cell = (rows[index], cols[index])
        return self.center(cell), 'chưa quét' if self.unknown[cell] else 'vật cản'

    def pose_clear(self, point, heading, extra=0.0):
        return self.footprint_collision(point, heading, extra=extra) is None

    def turn_ok(self, point, incoming, outgoing):
        return self.rotation_clear(point, incoming, wrap(outgoing - incoming))

    def rotation_clear(self, point, heading, delta):
        return self.rotation_collision(point, heading, delta) is None

    def rotation_collision(self, point, heading, delta):
        if abs(delta) < 1e-9:
            collision = self.footprint_collision(point, heading)
            return (collision, 0.0, 0.0) if collision is not None else None
        # Xa vật cản hơn bán kính quay thì cả vòng xoay đã nằm trong vùng trống.
        if self.clear_disk(point, TURN_CLEARANCE_M):
            return None
        angles, margin = turn_samples(delta)
        for offset in angles:
            collision = self.footprint_collision(point, heading + offset, extra=margin)
            if collision is not None:
                return collision, offset, margin
        return None

    def moving_clear(self, point, heading, distance, extra=0.0):
        return self.footprint_collision(point, heading, distance, extra) is None

    def body_segment_clear(self, a, b, extra=0.0):
        heading = math.atan2(b[1] - a[1], b[0] - a[0])
        return self.moving_clear(a, heading, math.dist(a, b), extra)

    def segment_clearance(self, a, b, *, cap=math.inf):
        """Khoảng cách từ hình quét khi tiến thẳng đến ô chặn gần nhất hoặc biên map."""
        heading = math.atan2(b[1] - a[1], b[0] - a[0])
        front, rear, left, right = body_limits()
        front += math.dist(a, b)
        bounds = (front, rear, left, right)
        c, s = math.cos(heading), math.sin(heading)
        xs = [a[0] + u*c - v*s for u in (-rear, front) for v in (-right, left)]
        ys = [a[1] + u*s + v*c for u in (-rear, front) for v in (-right, left)]
        xmin, xmax, ymin, ymax = min(xs), max(xs), min(ys), max(ys)
        step = self.resolution
        gap = max(0.0, min(cap, xmin-self.x, ymin-self.y,
                           self.x+self.width*step-xmax, self.y+self.height*step-ymax))
        if not gap:
            return 0.0
        # Chỉ các ô có cạnh trong hộp này mới có thể làm giảm khoảng hở.
        r0 = max(0, math.floor((ymin-gap-self.y)/step))
        c0 = max(0, math.floor((xmin-gap-self.x)/step))
        r1 = min(self.height, math.floor((ymax+gap-self.y)/step) + 1)
        c1 = min(self.width, math.floor((xmax+gap-self.x)/step) + 1)
        rows, cols = np.nonzero(self.blocked[r0:r1, c0:c1])
        for row, col in zip(rows, cols):
            gap = min(gap, footprint_cell_gap(a, heading, bounds, self.center((row+r0, col+c0)), step))
            if not gap or gap < cap < math.inf:
                break
        return gap

    def route_clearances(self, route):
        return tuple(self.segment_clearance(a, b) for a, b in zip(route, route[1:]))

    def has_route_clearance(self, route):
        return all(self.segment_clearance(a, b, cap=ROUTE_MIN_CLEARANCE_M) >= ROUTE_MIN_CLEARANCE_M
                   for a, b in zip(route, route[1:]))

    def edge_clear(self, a, b):
        return (super().edge_clear(a, b) and self.body_segment_clear(a, b)
                and (not self.required_edge_clearance or self.segment_clearance(
                    a, b, cap=self.required_edge_clearance) >= self.required_edge_clearance))

    def plan_auto(self, start, goal, heading, *, cancelled=None):
        started = perf_counter()
        # Worker dùng bản sao để A* không đổi costmap của GUI hoặc kiểm tra đang chạy.
        planner = copy(self)
        route = planner.route(start, goal, heading, cancelled=cancelled)
        gaps = planner.route_clearances(route)
        searches = 1
        if min(gaps, default=math.inf) < ROUTE_MIN_CLEARANCE_M:
            # Cạnh có hình quét tiến sát ô chặn thành cạnh cấm theo đúng hướng của xe.
            # A* duyệt tất cả cạnh còn lại trong một lượt, shortcut dùng cùng điều kiện.
            planner.required_edge_clearance = ROUTE_MIN_CLEARANCE_M
            searches += 1
            try:
                route = planner.route(start, goal, heading, cancelled=cancelled)
            except ValueError as exc:
                raise ValueError(f'Không có tuyến đủ hở {ROUTE_MIN_CLEARANCE_M*100:g} cm.') from exc
            gaps = planner.route_clearances(route)
            if min(gaps, default=math.inf) < ROUTE_MIN_CLEARANCE_M:
                raise ValueError(f'Không có tuyến đủ hở {ROUTE_MIN_CLEARANCE_M*100:g} cm.')
        return AutoPlan(route, gaps, searches, (perf_counter()-started)*1000)

    def route(self, start, goal, heading=None, *, cancelled=None):
        begin = perf_counter()
        self.last_plan = {'length_m': None, 'snapped_from': None}
        try:
            if not all(map(math.isfinite, (*start, *goal))) or not self.contains(goal):
                raise ValueError('Tọa độ đích không hợp lệ hoặc nằm ngoài map.')
            direction = math.atan2(goal[1] - start[1], goal[0] - start[0])
            if heading is None:
                heading = direction
            blocked = self.footprint_collision(start, heading)
            if blocked is not None:
                raise FootprintBlocked(*blocked)
            if not self.walkable(*self.cell(start)):
                raise ValueError('Tâm xe đang trong vùng đệm costmap. Kiểm tra lại vị trí.')
            if not self.walkable(*self.cell(goal)):
                raise ValueError('Đích nằm trên ô chưa quét, vật cản hoặc vùng đệm.')
            if math.dist(start, goal) < BRAKE_LEAD_M:
                route = [goal]
            elif self.cell(start) == self.cell(goal):
                route = [start, goal]
            else:
                cells = self.search(self.cell(start), self.cell(goal), heading, endpoints=(start, goal),
                                    cancelled=cancelled)
                points = [start, *(self.center(cell) for cell in cells[1:-1]), goal]
                route = self.shortcut(points, heading, cancelled=cancelled)
            if not self.path_clear(route, heading):
                raise ValueError('Không tìm được tuyến đủ khoảng hở cho thân xe và góc xoay.')
            if any(math.dist(a, b) < BRAKE_LEAD_M for a, b in zip(route, route[1:])):
                raise ValueError('Tuyến có đoạn ngắn hơn khoảng phanh. Chọn điểm đích xa hơn.')
            self.last_plan['length_m'] = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
            return route
        finally:
            self.last_plan['elapsed_ms'] = (perf_counter() - begin) * 1000



@dataclass
class PendingPlan:
    grid: MapGrid
    goal: tuple
    future: Future
    cancel: Event


@dataclass
class Recovery:
    goal: tuple
    stop: ObstacleStop
    stationary_at: float | None = None
    stationary_ticks: tuple | None = None
    request: PendingPlan | None = None


class AutoNavigation(Node):
    def __init__(self, send, report, draw_map, draw_pose, draw_route, draw_plan_error=None):
        # Dock dùng tọa độ hệ map. Chỉ bật gửi tự động khi xe thực sự khởi động ở dock.
        try:
            config = json.loads((WORKSPACE / 'config/navigation' / 'localization_config.json').read_text(encoding='utf-8'))
            self.dock = tuple(float(config['dock'][key]) for key in ('x_m', 'y_m', 'yaw_deg'))
            self.initial_xy_sigma = float(config['initialpose_sigma_xy_m'])
            self.initial_yaw_sigma = math.radians(float(config['initialpose_sigma_yaw_deg']))
            self.dock_pending = config['auto_initialpose_on_start']
            self.max_auto_tick_gap = float(config.get('max_auto_tick_gap_s', 0.50))
            if not 0.0 < self.max_auto_tick_gap <= 0.50:
                raise ValueError('max_auto_tick_gap_s phải lớn hơn 0 và tối đa 0.50 giây.')
            if (not isinstance(self.dock_pending, bool)
                    or not all(map(math.isfinite, (*self.dock, self.initial_xy_sigma, self.initial_yaw_sigma)))
                    or min(self.initial_xy_sigma, self.initial_yaw_sigma) <= 0):
                raise ValueError('Tọa độ dock hoặc độ bất định không hợp lệ.')
        except (OSError, KeyError, TypeError, ValueError) as exc:
            raise RuntimeError(f'Kiểm tra localization_config.json: {exc}') from exc

        context = Context()
        rclpy.init(args=[], context=context, signal_handler_options=SignalHandlerOptions.NO)
        super().__init__('qt_auto_navigation', context=context)
        self.send, self.report = send, report
        self.draw_map, self.draw_pose, self.draw_route = draw_map, draw_pose, draw_route
        self.draw_plan_error = draw_plan_error
        self.plan_executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='route_planner')
        self.pending_plan = None
        self.preview_wait_until = None
        self.ros_executor = SingleThreadedExecutor(context=context)  # Qt gọi tick() để chạy executor từng nhịp.
        self.ros_executor.add_node(self)
        self.tf = Buffer()
        self.create_subscription(OccupancyGrid, '/map', self.on_map, MAP_QOS)
        self.path_pub = self.create_publisher(RosPath, '/car/orthogonal_path', MAP_QOS)
        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)

        self.grid = self.map_key = self.scan = None
        self.pose = None
        self.pose_stamp = None
        self.pose_age = 0.0
        self.pose_velocity = (0.0, 0.0)
        self.samples = {}
        self.imu_mqtt_received_at = None
        self.imu_rate = 0.0
        self.route = []
        self.token = None
        self.recovery = None
        self.replan_count = 0
        self.last_replan_position = None
        self.last_motion = None
        self.log_file = self.writer = None
        self.next_update = 0.0
        self.next_pose_poll = 0.0
        self.last_slam_pose = None
        self.reset_requested_at = None
        self.last_tick_at = None

        # Nhận dữ liệu định vị cả khi Qt đang bận vẽ qua X11. Các callback
        # này chỉ cập nhật TF và mẫu ROS, thao tác GUI vẫn nằm trên luồng Qt.
        self.localization_node = Node('qt_auto_localization_input', context=context)
        self.listener = TransformListener(self.tf, self.localization_node)
        self.localization_node.create_subscription(
            LaserScan, '/scan_live', self.on_scan, qos_profile_sensor_data)
        self.localization_node.create_subscription(
            PoseWithCovarianceStamped, '/pose', self.on_slam_pose, 5)
        self.localization_executor = SingleThreadedExecutor(context=context)
        self.localization_executor.add_node(self.localization_node)
        self.localization_thread = Thread(target=self.localization_executor.spin, name='ros-localization')
        self.localization_thread.start()

    def on_slam_pose(self, message):
        if message.header.frame_id == 'map':
            self.last_slam_pose = message

    def reset_location(self, x, y, yaw_deg):
        if self.token is not None:
            raise ValueError('Bấm STOP trước khi đặt lại vị trí.')
        if not all(map(math.isfinite, (x, y, yaw_deg))):
            raise ValueError('Nhập X, Y theo mét và góc theo độ.')
        if self.grid is not None and not self.grid.contains((x, y)):
            raise ValueError('Vị trí nhập nằm ngoài map.')
        if self.initial_pose_pub.get_subscription_count() == 0:
            raise ValueError('Chưa có node định vị nhận /initialpose. Hãy bật launch định vị.')

        message = PoseWithCovarianceStamped()
        message.header.frame_id = 'map'
        now = self.get_clock().now()
        message.header.stamp = now.to_msg()
        message.pose.pose.position.x, message.pose.pose.position.y = x, y
        half_angle = math.radians(yaw_deg % 360) / 2
        message.pose.pose.orientation.z = math.sin(half_angle)
        message.pose.pose.orientation.w = math.cos(half_angle)
        for index, sigma in ((0, self.initial_xy_sigma), (7, self.initial_xy_sigma),
                             (35, self.initial_yaw_sigma)):
            message.pose.covariance[index] = sigma ** 2

        self.initial_pose_pub.publish(message)
        self.dock_pending = False
        self.reset_requested_at = now.nanoseconds
        self.publish_route([])
        self.clear_pose('Đang chờ LiDAR khớp lại với map.')
        self.report(f'Đã gửi vị trí ước lượng ({x:.2f}, {y:.2f}, {yaw_deg:.1f}°).')

    def on_map(self, message):
        info = message.info
        p, q = info.origin.position, info.origin.orientation
        key = (message.header.frame_id, info.width, info.height, info.resolution, p.x, p.y,
               q.x, q.y, q.z, q.w, message.data.tobytes())
        if key == self.map_key:
            return
        self.map_key = key
        self.cancel_plan('Map vừa thay đổi. Bấm Xem tuyến để tính lại.')
        try:
            self.grid = MapGrid(message)
        except ValueError as exc:
            self.grid = None
            self.draw_map(None)
            self.abort(str(exc))
            self.publish_route([])
            return
        self.draw_map(self.grid)
        if self.recovery is not None:
            self.abort('Map đổi trong lúc replan. Đã dừng AUTO.')
            return
        if self.route:
            remaining = (self.route if self.token is None else
                         self.route[self.segment - 1:])
            heading = (self.target_heading if self.token is not None
                       else self.pose[2] if self.pose else None)
            if not (self.grid.path_clear(remaining, heading) and self.grid.has_route_clearance(remaining)):
                self.abort('Map vừa thay đổi và tuyến bị chặn. Hãy xem lại tuyến.')  # Dừng nếu map mới chắn phần tuyến còn lại.
                self.publish_route([])

    def on_scan(self, message):
        self.scan = (message, monotonic())

    def set_sample(self, key, value, *, mqtt_received_at=None):
        now = monotonic()
        if key == 'imu':
            self.imu_mqtt_received_at = mqtt_received_at  # Chỉ ghi CSV; timestamps điều khiển giữ theo Qt.
            self.imu_rate = 0.0
            previous = self.samples.get('imu')
            if previous is not None and isinstance(value, (int, float)):
                angle, timestamp = previous
                dt = now - timestamp
                if isinstance(angle, (int, float)) and 0.05 <= dt <= TURN_MAX_SAMPLE_AGE_S:
                    self.imu_rate = wrap(math.radians(value - angle)) / dt
        self.samples[key] = (value, now)

    def publish_route(self, route):
        if not route:
            self.preview_wait_until = None
            self.cancel_plan()
        self.route = route
        path = RosPath()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y in route:
            point = PoseStamped()
            point.header = path.header
            point.pose.position.x, point.pose.position.y = x, y
            point.pose.orientation.w = 1.0
            path.poses.append(point)
        self.path_pub.publish(path)  # Phát tuyến để RViz xem cùng tuyến Qt vẽ.
        self.draw_route(route)

    def plan(self, goal):
        if self.token is not None:
            raise ValueError('Đợi phiên AUTO kết thúc trước khi xem tuyến mới.')
        self.publish_route([])
        self.pending_plan = self.submit_plan(goal)
        self.report('Đang tính tuyến…')

    def submit_plan(self, goal):
        if self.grid is None:
            raise ValueError('Chưa nhận /map từ SLAM Toolbox.')
        if self.pose is None:
            raise ValueError('Chưa nhận TF map → base_link. Kiểm tra SLAM và odometry.')
        # Chỉ tính tuyến trên worker. Qt, DDS và MQTT tiếp tục chạy trên luồng cũ.
        grid, pose = self.grid, self.pose
        cancel = Event()
        future = self.plan_executor.submit(grid.plan_auto, pose[:2], goal, pose[2], cancelled=cancel.is_set)
        return PendingPlan(grid, goal, future, cancel)

    def cancel_plan(self, reason=None):
        request = self.pending_plan
        if request is None:
            return
        self.pending_plan = None
        request.cancel.set()
        request.future.cancel()
        if reason:
            self.report(reason)

    def poll_plan(self):
        request = self.pending_plan
        if request is None or self.pose is None or not request.future.done():
            return
        self.pending_plan = None
        grid = request.grid
        try:
            plan = request.future.result()
            if grid is not self.grid:
                raise ValueError('Map đã thay đổi. Bấm Xem tuyến để tính lại.')
            route = self.validate_preview(plan.points)
        except CancelledError:
            self.report('Đã hủy tính tuyến.')
            return
        except ValueError as exc:
            if self.draw_plan_error is None:
                self.report(str(exc))
            else:
                self.draw_plan_error(request.goal, exc)
            return
        except Exception as exc:
            self.get_logger().error(f'Lỗi tính tuyến: {exc}')
            self.report('Có lỗi khi tính tuyến. Hãy bấm Xem tuyến lại.')
            return
        self.publish_route(route)
        if len(route) == 1:
            self.report('Xe đang ở gần điểm đích.')
            return
        length = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
        gaps = (grid.segment_clearance(*route[:2]), *plan.clearances[1:])
        detail = ', '.join(f'{gap*100:.1f}' for gap in gaps)
        summary = (f'Tuyến {length:.2f} m · Hở từng đoạn {detail} cm · '
                   f'{plan.searches} lượt A* · {plan.elapsed_ms:.0f} ms')
        self.get_logger().info(summary)
        self.report(summary)

    def validate_preview(self, route):
        if not route:
            raise ValueError('Không tìm được tuyến hợp lệ.')
        pose = self.pose
        if pose is None:
            raise ValueError('Chưa có định vị mới để kiểm tra tuyến.')
        limit = START_DRIFT_M if len(route) >= 2 else BRAKE_LEAD_M
        if math.dist(pose[:2], route[0]) > limit:
            raise ValueError('Xe đã dịch chuyển. Bấm Xem tuyến để tính lại.')
        if len(route) >= 2:
            route = [pose[:2], *route[1:]]
            if (math.dist(*route[:2]) < BRAKE_LEAD_M or not self.grid.path_clear(route, pose[2])
                    or not self.grid.has_route_clearance(route)):
                raise ValueError('Tuyến chưa đủ khoảng hở ở pose mới. Bấm Xem tuyến để tính lại.')
        return route

    def restore_preview(self):
        deadline = self.preview_wait_until
        if deadline is None:
            return
        self.preview_wait_until = None
        if monotonic() >= deadline:
            self.publish_route([])
            self.report('Đã hết thời gian chờ định vị. Bấm Xem tuyến để tính lại.')
        elif self.route:
            try:
                route = self.validate_preview(self.route)
            except ValueError as exc:
                self.publish_route([])
                self.report(str(exc))
            else:
                self.publish_route(route)
                self.report('Định vị đã trở lại. Tuyến đã được kiểm tra lại.')
        elif self.pending_plan is not None:
            self.report('Định vị đã trở lại. Đang kiểm tra tuyến…')

    def check_telemetry(self):
        if self.pose is None:
            raise ValueError('Mất định vị. Đã dừng AUTO.')
        for key, label in (('encoder', 'encoder'), ('imu', 'MPU'), ('pwm', 'PWM từ STM32')):
            if key not in self.samples or monotonic() - self.samples[key][1] > SAMPLE_STALE_S:
                raise ValueError(f'Chưa có dữ liệu {label} mới.')
        if not isinstance(self.samples['imu'][0], (int, float)):
            raise ValueError('MPU chưa hiệu chuẩn xong.')

    def inputs(self, *, verify_localization=False):
        self.check_telemetry()
        turning = self.token is not None and (
            self.phase in ('turn', 'turn_trim')
            or self.phase == 'braking' and self.after_brake == 'straight')
        forward = self.token is not None and (
            self.phase == 'straight'
            or self.phase == 'braking' and self.after_brake in ('next', 'recenter'))
        position, heading = self.pose[:2], self.pose[2]
        angular_distance = self.turn_lookahead(heading) if turning else 0.0
        speed = max(0.0, self.pose_velocity[0] * math.cos(heading)
                    + self.pose_velocity[1] * math.sin(heading))
        forward_distance = distance_to_brake = probe = 0.0
        if forward:
            distance_to_brake = speed * (self.pose_age + 0.22)
            if distance_to_brake > 0.40:
                raise ValueError('Odometry quá trễ hoặc tốc độ quá cao để tránh vật cản. Đã dừng AUTO.')
            if self.phase == 'straight':
                a = self.route[self.segment - 1]
                along = sum((value - start) * component for value, start, component
                            in zip(position, a, self.axis))
                probe = min(0.06, max(0.0, self.length - along))
            forward_distance = max(probe, distance_to_brake)
        try:
            offset = margin = 0.0
            if turning:
                hit = self.grid.rotation_collision(position, heading, angular_distance)
                collision = None
                if hit is not None:
                    collision, offset, margin = hit
            else:
                collision = self.grid.footprint_collision(position, heading, forward_distance)
            if collision is not None:
                cell, reason = collision
                message = 'Map: footprint vượt ra ngoài bản đồ. Đã dừng AUTO.'
                if cell is not None:
                    x, y = cell
                    message = f'Map chạm ô ({x:+.3f}, {y:+.3f}) m · {reason}. Đã dừng AUTO.'
                raise ObstacleStop(message, 'map', cell, kind=reason,
                                   rotation_offset=offset, rotation_padding=margin)
            self.scan_clear(angular_distance, forward_distance, verify_localization=verify_localization)
        except ObstacleStop as exc:
            exc.forward_distance = forward_distance
            exc.brake_estimate = distance_to_brake
            exc.forward_probe = probe
            exc.rotation_lookahead = angular_distance
            raise

    def turn_lookahead(self, heading):
        lag = self.pose_age + TURN_SAFETY_LOOKAHEAD_S
        if self.phase == 'braking':
            return max(-math.radians(35), min(math.radians(35), self.imu_rate * lag))
        sign = 1 if self.turn_direction == 5 else -1
        coast = min(math.radians(35), max(0.0, sign * self.imu_rate) * lag)
        remaining = max(0.0, sign * wrap(self.target_heading - heading))
        return sign * max(coast, min(math.radians(12), remaining + self.alignment_tolerance))

    def scan_in_base(self):
        """Trả (x, y, dùng để khớp map, khoảng cách đo từ LiDAR) cho mỗi điểm."""
        latest = self.scan
        if latest is None:
            raise PoseDataDelayed('Chưa nhận LiDAR /scan_live.')
        scan, received = latest
        stamp = Time.from_msg(scan.header.stamp)
        age = abs((self.get_clock().now() - stamp).nanoseconds) / 1e9
        if not scan.ranges or monotonic() - received > SAMPLE_STALE_S or age > SAMPLE_STALE_S:
            raise PoseDataDelayed('LiDAR /scan_live bị gián đoạn hoặc sai đồng hồ.')
        try:
            transform = self.tf.lookup_transform('base_link', scan.header.frame_id, Time())
        except TransformException as exc:
            raise ValueError('Thiếu TF base_link → LiDAR.') from exc
        translate, rotation = transform.transform.translation, transform.transform.rotation
        # Project the scan plane to the base plane, including rotated installations.
        u = 1 - 2 * (rotation.y ** 2 + rotation.z ** 2)
        v = 2 * (rotation.x * rotation.y - rotation.w * rotation.z)
        w = 2 * (rotation.x * rotation.y + rotation.w * rotation.z)
        z = 1 - 2 * (rotation.x ** 2 + rotation.z ** 2)
        points = []
        for index, distance in enumerate(scan.ranges):
            if not scan.range_min <= distance <= scan.range_max or not math.isfinite(distance):
                continue
            phi = scan.angle_min + index * scan.angle_increment
            local_x, local_y = distance * math.cos(phi), distance * math.sin(phi)
            x = translate.x + u * local_x + v * local_y  # Chiếu điểm đo từ frame laser về frame thân xe.
            y = translate.y + w * local_x + z * local_y
            points.append((x, y, index % 3 == 0 and distance < min(scan.range_max, 4.0), distance))
        if not points:
            raise ValueError('LiDAR chưa có điểm đo hợp lệ.')
        return points

    def scan_clear(self, angular_distance=0.0, forward_distance=0.0, *, verify_localization=False):
        angles, margin = turn_samples(angular_distance) if angular_distance else ((0.0,), 0.0)
        axes = [(a, math.cos(a), math.sin(a)) for a in angles]
        front, rear, left, right = body_limits(margin)
        points = self.scan_in_base()
        for x, y, _, distance in points:
            for offset, cosine, sine in axes:
                u, v = x*cosine + y*sine, -x*sine + y*cosine
                if -rear <= u <= front + forward_distance and -right <= v <= left:
                    raise ObstacleStop(
                        f'LiDAR có điểm cản cách đầu quét {distance * 100:.1f} cm. Đã dừng AUTO.',
                        'lidar', (x, y), laser_range=distance,
                        rotation_offset=offset, rotation_padding=margin)
        if verify_localization:
            residual = self.grid.scan_residual([(x, y) for x, y, use, _ in points if use], self.pose)
            if residual is not None and residual > self.grid.config['MAX_SCAN_MAP_RESIDUAL_M']:
                raise ValueError(f'Scan lệch map trung bình {residual:.2f} m tại vị trí TF. Kiểm tra định vị trước khi chạy.')

    def start(self):
        if self.token is not None:
            return
        if len(self.route) < 2:
            raise ValueError('Hãy xem tuyến trước khi chạy.')
        self.inputs(verify_localization=True)
        route = self.validate_preview(self.route)
        if any(self.samples['pwm'][0][:2]):
            raise ValueError('Đợi PWM hai bánh về 0 trước khi chạy AUTO.')

        self.publish_route(route)
        self.segment = 1
        self.phase = 'arming'
        self.phase_since = self.last_send = monotonic()
        self.previous_pose = self.pose
        filename = WORKSPACE / 'log' / f'auto_orthogonal_{token_hex(6)}.csv'
        filename.parent.mkdir(exist_ok=True)
        self.log_file = filename.open('x', newline='', encoding='utf-8', buffering=1)
        self.writer = csv.writer(self.log_file)
        self.writer.writerow((*TELEMETRY_COLUMNS, *STOP_COLUMNS, *REPLAN_COLUMNS))
        self.run_since = self.phase_since
        self.target_heading = None
        self.max_cross_track = 0.0
        self.replan_count = 0
        self.last_replan_position = None
        self.last_motion = None
        self.token = token_hex(8)
        if not self.transmit('ARM', qos=1):  # Yêu cầu Pi xác nhận phiên đã sẵn sàng.
            self.abort('MQTT không gửi được yêu cầu chạy AUTO.')
            return
        self.report(f'Đang chờ Pi xác nhận AUTO. Log {filename.name}')

    def transmit(self, action, qos=0):
        return self.send(f'TEST,{self.token},{action}', qos)

    def bridge_reply(self, payload):
        if self.token is None:
            return
        prefix = f'TEST,{self.token},'.encode('ascii')
        if not payload.startswith(prefix):
            return
        state = payload[len(prefix):]
        if state == b'ARMED' and self.phase == 'arming':
            self.brake('segment')  # Đợi xe đứng yên trước khi vào đoạn đầu.
        elif state.startswith(b'REJECTED,'):
            reason = self.rejection_message(state.split(b',')[1:])
            if reason is not None:
                self.abort(reason)
        elif state == b'REJECTED':
            if self.phase == 'arming':
                reason = 'Pi từ chối mở phiên AUTO. Kiểm tra cờ --allow-auto và phản hồi PIV? của STM32.'
            elif self.last_motion is not None:
                direction, pwm = self.last_motion
                motion = {1: 'tiến', 5: 'quay trái tại chỗ', 6: 'quay phải tại chỗ'}.get(direction, 'di chuyển')
                reason = f'Phiên AUTO bị từ chối khi {motion} ở PWM {pwm}%. Đã yêu cầu dừng.'
            else:
                reason = 'Pi hoặc STM32 từ chối phiên AUTO sau khi đã xác nhận. Đã yêu cầu dừng.'
            self.abort(reason)
        elif state == b'CANCELLED':
            self.abort('Pi đã dừng phiên AUTO.')

    @staticmethod
    def rejection_message(fields):
        if not fields:
            return None
        setup = {
            b'AUTO_DISABLED': 'Bridge chưa bật --allow-auto.',
            b'AUTO_BUSY': 'Bridge đang xử lý phiên hoặc lệnh khác.',
            b'PIVOT_UNSUPPORTED': 'STM32 chưa trả ACK,PIVOT cho PIV?.',
        }
        if len(fields) == 1 and fields[0] in setup:
            return f'Pi từ chối mở AUTO · {setup[fields[0]]}'
        if len(fields) not in (4, 7) or fields[0] != b'DRIVE':
            return None
        try:
            _, direction, pwm, code, *snapshot = (field.decode('ascii') for field in fields)
            int(direction)
            int(pwm)
            if snapshot:
                left, right, gap = map(int, snapshot)
        except (ValueError, UnicodeError):
            return None
        message = f'STM32 từ chối DRIVE,{direction},{pwm} · {code}.'
        encoder_side = {'ENCODER_LEFT': 'trái', 'ENCODER_RIGHT': 'phải', 'ENCODER_BOTH': 'cả hai'}
        if code in encoder_side and snapshot:
            message += (f' Encoder {encoder_side} không hợp lệ. Tick theo chiều lệnh '
                        f'L={left}, R={right}, cách mẫu hợp lệ {gap} ms.')
        if code == 'LEGACY_ERR':
            message += ' Firmware trả ERR chung.'
        return message

    def abort(self, reason=None, *, detail=''):
        active = self.token is not None
        if active:
            self.transmit('END', qos=1)  # Báo bridge kết thúc phiên trước khi tính và ghi chẩn đoán.
            self.token = None
        recovery, self.recovery = self.recovery, None
        if recovery is not None and recovery.request is not None:
            recovery.request.cancel.set()
            recovery.request.future.cancel()
        message = (str(reason) + detail) if reason else None
        if self.log_file is not None:
            try:
                if active and isinstance(reason, ObstacleStop):
                    message += self.write_obstacle_stop(reason)
                if recovery is not None:
                    self.write_replan_event('stopped', message or 'Kết thúc phiên.')
            except (OSError, csv.Error) as exc:
                message = (message or 'Đã dừng AUTO.') + f' Lỗi ghi CSV chẩn đoán: {exc}'
            finally:
                try:
                    self.log_file.close()
                finally:
                    self.log_file = self.writer = None
        if recovery is not None:
            self.publish_route([])
        if message:
            if active:
                self.get_logger().info(f'AUTO kết thúc · {message}')
            self.report(message)

    def write_obstacle_stop(self, stop, *, snapshot=None):
        position, heading = self.pose[:2], self.pose[2]
        sample_heading = heading + stop.rotation_offset
        static_bounds = body_limits()
        front, rear, left, right = static_bounds
        forward_bounds = (front + stop.forward_distance, rear, left, right)
        margin = stop.rotation_padding
        forecast_bounds = tuple(side + margin for side in forward_bounds)
        body = static = without_turn_margin = forecast = None
        cx = cy = None
        if stop.source == 'map' and stop.contact is not None:
            cx, cy = stop.contact
            resolution = self.grid.resolution
            body = footprint_cell_gap(position, heading, (FRONT_M, REAR_M, LEFT_M, RIGHT_M),
                                      stop.contact, resolution)
            static = footprint_cell_gap(position, heading, static_bounds, stop.contact, resolution)
            without_turn_margin = footprint_cell_gap(position, sample_heading, forward_bounds,
                                                     stop.contact, resolution)
            forecast = footprint_cell_gap(position, sample_heading, forecast_bounds, stop.contact, resolution)
        elif stop.source == 'lidar':
            x, y = stop.contact
            c, s = math.cos(stop.rotation_offset), math.sin(stop.rotation_offset)
            sample_point = (x*c + y*s, -x*s + y*c)
            body = point_body_gap((x, y), (FRONT_M, REAR_M, LEFT_M, RIGHT_M))
            static = point_body_gap((x, y), static_bounds)
            without_turn_margin = point_body_gap(sample_point, forward_bounds)
            forecast = point_body_gap(sample_point, forecast_bounds)
        sweep_deg = math.degrees(stop.rotation_lookahead)
        sample_deg = math.degrees(stop.rotation_offset)
        telemetry = snapshot if snapshot is not None else self.telemetry_row(monotonic())
        self.writer.writerow((*telemetry, stop.source, str(stop), cx, cy, stop.kind,
                              stop.laser_range, body, static, without_turn_margin, forecast,
                              stop.forward_distance, stop.brake_estimate, stop.forward_probe,
                              self.pose_age, sweep_deg, sample_deg, margin,
                              self.replan_count, 'obstacle', ''))
        summary = '' if body is None else (
            f' Hở thân {body*100:.1f} cm · có đệm {static*100:.1f} cm · sau dự báo {forecast*100:.1f} cm.')
        return (summary + f' Dò tiến {stop.forward_distance*100:.1f} cm '
                f'(phanh {stop.brake_estimate*100:.1f} cm, dò tối thiểu {stop.forward_probe*100:.1f} cm)'
                f' · xoay dự báo {sweep_deg:+.1f}°, mẫu chặn {sample_deg:+.1f}°, đệm thêm {margin*100:.1f} cm.')

    def write_replan_event(self, event, detail):
        now = monotonic()
        if self.pose is None or any(key not in self.samples for key in ('encoder', 'pwm', 'imu')):
            # Hàng kết thúc vẫn có lý do nếu định vị hoặc telemetry đã mất.
            row = (round(now-self.run_since, 3), self.segment, self.phase, *(None,) * (len(TELEMETRY_COLUMNS)-3))
        else:
            row = self.telemetry_row(now)
        self.writer.writerow((*row, *(None,) * len(STOP_COLUMNS), self.replan_count, event, detail))

    def start_recovery(self, stop):
        if self.phase == 'arming' or self.recovery is not None or len(self.route) < 2:
            self.abort(stop)
            return
        if self.replan_count >= MAX_REPLANS:
            self.abort(stop, detail=f' Đã hết {MAX_REPLANS} lượt replan cho đích này.')
            self.publish_route([])
            return
        snapshot = self.telemetry_row(monotonic())
        self.brake('replan')  # Dùng STOP hiện có và giữ phiên bằng lệnh 0 trong lúc chờ.
        self.recovery = Recovery(self.route[-1], stop)
        detail = self.write_obstacle_stop(stop, snapshot=snapshot)
        cause = str(stop).replace(' Đã dừng AUTO.', '')
        self.report(f'{cause} Đang phanh trước khi replan.{detail}')

    def recovery_position(self):
        # Xác nhận có dịch chuyển cả trên map lẫn odom, tránh đếm nhảy pose là tiến độ.
        try:
            transform = self.tf.lookup_transform('odom', 'base_link', Time())
        except TransformException as exc:
            raise ValueError('Thiếu odom khi replan. Đã dừng AUTO.') from exc
        stamp = Time.from_msg(transform.header.stamp).nanoseconds
        now = self.get_clock().now().nanoseconds
        if stamp <= 0 or abs(now-stamp)/1e9 > POSE_STALE_S:
            raise ValueError('Odom quá cũ khi replan. Đã dừng AUTO.')
        p = transform.transform.translation
        if not all(map(math.isfinite, (p.x, p.y))):
            raise ValueError('Odom không hợp lệ khi replan. Đã dừng AUTO.')
        return self.pose[:2], (p.x, p.y)

    def recover(self, now):
        recovery = self.recovery
        self.check_telemetry()
        self.scan_in_base()  # Mất scan trong lúc chờ cũng hủy phiên.
        ticks, encoder_stamp = self.samples['encoder']
        if recovery.stationary_at is None:
            if not self.wait_still(now) or encoder_stamp <= self.phase_since:
                return
            recovery.stationary_at = now
            recovery.stationary_ticks = ticks
            self.write_replan_event('stationary', 'PWM đã về 0, encoder xác nhận xe đứng yên.')
        else:
            self.drive(0, 1)
            if any(self.samples['pwm'][0][:2]) or max(
                    abs(a-b) for a, b in zip(ticks, recovery.stationary_ticks)) > 3:
                raise ValueError('Xe dịch chuyển khi đang chờ replan. Đã dừng AUTO.')

        if now - recovery.stationary_at < REPLAN_COOLDOWN_S:
            return
        if (recovery.stop.source == 'lidar' and recovery.request is None
                and now-recovery.stationary_at >= REPLAN_WAIT_S):
            raise ValueError('Hết thời gian chờ LiDAR xác nhận đường trống. Đã dừng AUTO.')
        if self.scan[1] <= recovery.stationary_at:
            return
        if recovery.stop.source == 'lidar':
            try:
                self.scan_clear(recovery.stop.rotation_lookahead, recovery.stop.forward_distance)
            except ObstacleStop as exc:
                if recovery.request is not None:
                    raise ValueError('Vật cản LiDAR còn trong vùng dự báo. Đã dừng AUTO.') from exc
                return

        request = recovery.request
        if request is None:
            position = self.recovery_position()
            if (self.last_replan_position is not None
                    and min(math.dist(a,b) for a,b in zip(position,self.last_replan_position)) < REPLAN_MIN_PROGRESS_M):
                raise ValueError(f'Xe chưa tiến thêm {REPLAN_MIN_PROGRESS_M:.2f} m từ lần replan trước. Đã dừng AUTO.')
            recovery.request = self.submit_plan(recovery.goal)
            self.replan_count += 1
            label = f'Replan lần {self.replan_count}/{MAX_REPLANS}'
            self.write_replan_event('planning', label)
            self.report(f'{label} · Xe đứng yên, đang tính tuyến…')
            return
        if not request.future.done():
            return
        if request.grid is not self.grid:
            raise ValueError('Map đã đổi trong lúc replan. Đã dừng AUTO.')
        try:
            plan = request.future.result()
        except CancelledError as exc:
            raise ValueError('Đã hủy replan. Xe dừng.') from exc
        except Exception as exc:
            raise ValueError(f'Replan lần {self.replan_count}/{MAX_REPLANS} thất bại · {exc}') from exc
        route = self.validate_preview(plan.points)
        self.inputs(verify_localization=True)  # Kiểm tra lại dữ liệu mới và thân xe trước khi kết thúc chế độ chờ.
        if len(route) == 1:
            self.abort('Xe đã ở gần đích sau khi phanh.')
            return
        self.last_replan_position = self.recovery_position()
        self.segment = 1
        self.previous_pose = self.pose
        self.publish_route(route)
        gaps = (self.grid.segment_clearance(*route[:2]), *plan.clearances[1:])
        self.report(f'Replan lần {self.replan_count}/{MAX_REPLANS} · Tuyến mới đủ hở.')
        self.begin_segment()
        if self.token is not None:
            self.write_replan_event('resume', f'Hở tối thiểu {min(gaps)*100:.1f} cm.')
            self.recovery = None  # Lượt điều khiển sau vẫn phải qua inputs() trước khi phát chuyển động.

    def close(self):
        self.abort()
        self.cancel_plan()
        self.plan_executor.shutdown(wait=False, cancel_futures=True)
        self.localization_executor.shutdown()
        self.localization_thread.join()
        self.localization_node.destroy_node()
        self.ros_executor.shutdown()
        self.destroy_node()
        rclpy.try_shutdown(context=self.context)

    def check_control_gap(self, elapsed):
        if elapsed >= self.max_auto_tick_gap:
            raise ValueError(f'Vòng điều khiển Qt trễ {elapsed:.2f} s. Đã yêu cầu dừng AUTO.')

    def drive(self, direction, pwm):
        now = monotonic()
        if direction and self.last_tick_at is not None:
            self.check_control_gap(now - self.last_tick_at)
        if now - self.last_send >= 0.09:  # Giới hạn tần suất gửi lệnh AUTO.
            if not self.transmit(f'DRIVE,{direction},{pwm}'):
                raise ValueError('Mất đường gửi lệnh AUTO qua MQTT.')
            if direction:
                self.last_motion = (direction, pwm)
            self.last_send = monotonic()

    def brake(self, next_step):
        self.phase, self.phase_since = 'braking', monotonic()
        self.after_brake = next_step  # Ghi nhớ pha tiếp theo sau khi xe đứng yên.
        self.still_since = self.phase_since
        self.brake_ticks = self.samples['encoder'][0]
        self.last_send = -math.inf
        self.drive(0, 1)

    def begin_segment(self):
        while self.segment < len(self.route):
            a, b = self.route[self.segment - 1:self.segment + 1]
            length = math.dist(a, b)
            if length >= BRAKE_LEAD_M:
                self.length = length
                self.axis = ((b[0] - a[0]) / length, (b[1] - a[1]) / length)
                self.target_heading = math.atan2(self.axis[1], self.axis[0])
                self.narrow = not self.grid.body_segment_clear(a, b, NARROW_MARGIN_M)
                self.segment_started = None
                self.heading_corrections = 0
                self.last_correction_along = -math.inf
                self.report(f'Đoạn {self.segment}/{len(self.route) - 1} · Căn hướng.')
                self.start_alignment(monotonic())
                return
            self.segment += 1
        error = math.dist(self.pose[:2], self.route[-1])
        if error > ARRIVAL_M:
            self.abort(f'Dừng ngoài dung sai đích · Còn cách {error:.3f} m.')
        else:
            self.abort(f'Đã đến đích theo TF · Lệch đích {error:.3f} m · Lệch ngang lớn nhất {self.max_cross_track:.3f} m.')

    def start_alignment(self, now):
        self.alignment_tolerance = NARROW_TURN_TOL if self.narrow else TURN_TOL
        # Lấy góc map khi đứng yên làm gốc thay đổi góc MPU cho lần căn này.
        self.turn_offset = wrap(self.pose[2] - math.radians(self.samples['imu'][0]))
        self.turn_attempts = 0
        self.trim_no_gain = 0
        self.trim_error = self.trim_deadline = None
        error = self.turn_error()
        if abs(error) <= CONTINUOUS_START:
            self.align_or_drive(now, error)
        else:
            self.phase, self.phase_since = 'turn', now
            self.turn_direction = 5 if error > 0 else 6

    def recenter_segment(self, now):
        current = self.pose[:2]
        waypoint = self.route[self.segment]
        if math.dist(current, waypoint) <= ARRIVAL_M:
            self.segment += 1
            self.begin_segment()
            return
        # Kiểm tra đoạn nối từ pose thực sau khi phanh, cả góc xoay và các điểm sau đó.
        remaining = [current, *self.route[self.segment:]]
        if not (self.grid.path_clear(remaining, self.pose[2]) and self.grid.has_route_clearance(remaining)):
            raise ValueError('Đường quay lại tuyến chưa đủ khoảng hở. Đã dừng AUTO.')
        self.target_heading = math.atan2(waypoint[1] - current[1], waypoint[0] - current[0])
        self.narrow = self.narrow or not self.grid.body_segment_clear(current, waypoint, NARROW_MARGIN_M)
        self.start_alignment(now)

    def wait_still(self, now):
        self.drive(0, 1)
        ticks, encoder_stamp = self.samples['encoder']
        pwm, pwm_stamp = self.samples['pwm']
        turn_samples_old = (self.after_brake == 'straight'
                            and min(encoder_stamp, self.samples['imu'][1]) < self.phase_since)
        if turn_samples_old or any(pwm[:2]) or pwm_stamp < self.phase_since or max(
                abs(a - b) for a, b in zip(ticks, self.brake_ticks)) > 3:
            self.still_since, self.brake_ticks = now, ticks
        if now - self.phase_since > 2.5:
            raise ValueError('Xe chưa dừng hẳn sau lệnh dừng.')
        return now - self.still_since >= 0.35

    def finish_brake(self, now, imu_error, trim_gain_deg):
        if self.after_brake == 'straight':
            self.align_or_drive(now, imu_error, trim_gain_deg)
        elif self.after_brake == 'segment':
            self.begin_segment()
        elif self.after_brake == 'recenter':
            self.recenter_segment(now)
        else:
            error = math.dist(self.pose[:2], self.route[self.segment])
            if error > ARRIVAL_M:
                raise ValueError(f'Lệch điểm cuối đoạn {self.segment} {error:.3f} m.')
            self.segment += 1
            self.begin_segment()

    def turn_error(self):
        imu, received = self.samples['imu']
        if monotonic() - received > TURN_MAX_SAMPLE_AGE_S:
            raise ValueError('Mẫu MPU đến trễ trong lúc căn hướng.')
        return wrap(self.target_heading - self.turn_offset - math.radians(imu))

    def align_or_drive(self, now, imu_error, trim_gain_deg=None):
        # Sau khi dừng, dùng góc map mới để quyết định căn tiếp hay chạy thẳng.
        error = wrap(self.target_heading - self.pose[2])
        if abs(wrap(error - imu_error)) > TURN_MAP_TOL:
            raise ValueError(f'Góc sau khi dừng lệch {math.degrees(error):+.1f}° trên map, '
                             f'{math.degrees(imu_error):+.1f}° theo MPU. Hãy kiểm tra định vị.')
        if trim_gain_deg is not None:
            minimum = HEADING_CONFIG['TRIM_MIN_GAIN_DEG']
            self.trim_no_gain = self.trim_no_gain + 1 if trim_gain_deg < minimum else 0
            if self.trim_no_gain >= HEADING_CONFIG['TRIM_NO_GAIN_LIMIT']:
                raise ValueError(f'{self.trim_no_gain} xung liên tiếp cải thiện dưới {minimum:g}° '
                                 f'theo MPU. Còn lệch {math.degrees(error):+.1f}° trên map. Đã dừng AUTO.')

        remaining = abs(error)
        if remaining <= self.alignment_tolerance:
            self.phase, self.phase_since = 'straight', now
            if self.segment_started is None:
                self.segment_started = now
            self.report(f'Đoạn {self.segment}/{len(self.route) - 1} · Chạy thẳng.')
            return

        if self.turn_attempts >= TURN_MAX_TRIMS:
            raise ValueError(f'Căn hướng đã hết {self.turn_attempts}/{TURN_MAX_TRIMS} nhịp bù. '
                             f'Còn lệch {math.degrees(error):+.1f}° trên map, '
                             f'dung sai ±{math.degrees(self.alignment_tolerance):g}°. Đã dừng AUTO.')
        if remaining > CONTINUOUS_START:
            raise ValueError(f'Sau khi phanh, góc trên map còn lệch {math.degrees(error):+.1f}°, '
                             f'vượt giới hạn bù {math.degrees(CONTINUOUS_START):g}°. Đã dừng AUTO.')
        if self.trim_error is not None:
            improvement = abs(self.trim_error) - remaining
            if improvement < -math.radians(2) or (self.trim_error * error < 0 and improvement < math.radians(1)):
                raise ValueError(f'Sai số căn hướng còn {math.degrees(error):+.1f}° sau khi bù. Đã dừng AUTO.')

        # Đồng bộ gốc MPU tại vị trí đứng yên cho nhịp quay kế tiếp.
        self.turn_offset = wrap(self.pose[2] - math.radians(self.samples['imu'][0]))
        self.turn_attempts += 1
        self.trim_error = error
        self.trim_pulse_ms = min(HEADING_CONFIG['TRIM_MAX_MS'], max(
            HEADING_CONFIG['TRIM_MIN_MS'], math.degrees(remaining) / HEADING_CONFIG['GAIN_DEG_PER_MS']))
        self.turn_direction = 5 if error > 0 else 6
        self.trim_deadline = None
        self.phase, self.phase_since = 'turn_trim', now
        self.last_send = -math.inf

    def track_turn(self, now, error):
        if self.phase == 'turn_trim':
            if self.trim_deadline is not None and now >= self.trim_deadline:
                self.brake('straight')
            else:
                self.drive(self.turn_direction, PIVOT_TRIM_PWM)
                if self.trim_deadline is None:
                    self.trim_deadline = self.last_send + self.trim_pulse_ms / 1000.0
            return

        direction_sign = 1 if self.turn_direction == 5 else -1
        imu_age = max(0.0, now - self.samples['imu'][1])
        signed_rate = direction_sign * self.imu_rate
        elapsed = now - self.phase_since
        if elapsed > 0.4 and signed_rate < -math.radians(12):
            raise ValueError('Xe quay ngược với chiều lệnh. Đã dừng AUTO.')
        closing_rate = max(0.0, signed_rate)
        # Bù góc trượt đã đo. Tốc độ MPU chỉ bù phần góc đã đi trong lúc chờ mẫu.
        travel_before_stop = min(CONTINUOUS_START, CONTINUOUS_COAST + closing_rate * imu_age)
        remaining = direction_sign * error - travel_before_stop
        if (abs(error) <= self.alignment_tolerance or remaining <= CONTINUOUS_HANDOFF
                or (direction_sign * error <= CONTINUOUS_START
                    and closing_rate < math.radians(8) and elapsed > 0.6)):
            self.brake('straight')
        elif elapsed > 12:
            raise ValueError('Quay quá thời gian cho phép.')
        else:
            # Chỉ pha này quay liên tục. Các xung bù chạy sau khi phanh.
            self.drive(self.turn_direction, PIVOT_PWM)

    def telemetry_row(self, now, cross=None, turn_error=None, trimming=False, trim_gain_deg=None):
        x, y, heading = self.pose
        pwm_left, pwm_right, heading_hold = self.samples['pwm'][0]
        imu_age = (None if self.imu_mqtt_received_at is None
                   else max(0.0, now - self.imu_mqtt_received_at))
        return (round(now - self.run_since, 3), self.segment, self.phase, x, y, math.degrees(heading),
                math.degrees(self.target_heading) if self.target_heading is not None else '',
                self.samples['imu'][0], *self.samples['encoder'][0],
                pwm_left / 10, pwm_right / 10, int(heading_hold), cross,
                math.degrees(turn_error) if turn_error is not None else None,
                math.degrees(self.imu_rate), PIVOT_TRIM_PWM if trimming else None,
                self.trim_pulse_ms if trimming else None, trim_gain_deg, imu_age)

    def track(self, now):
        if self.phase == 'arming':  # Chờ bridge xác nhận trước khi điều khiển.
            if now - self.phase_since > 2.0:
                raise ValueError('Pi chưa xác nhận AUTO. Kiểm tra bridge trên Pi đã bật quyền chạy AUTO.')
            return
        x, y, theta = self.pose
        if (math.dist(self.pose[:2], self.previous_pose[:2]) > 0.23
                or abs(wrap(theta - self.previous_pose[2])) > math.radians(30)):
            raise ValueError('Vị trí hoặc góc TF thay đổi đột ngột.')
        self.previous_pose = self.pose

        cross = None
        if self.phase == 'straight':
            base_x, base_y = self.route[self.segment - 1]
            dx, dy = x - base_x, y - base_y
            ux, uy = self.axis
            along = dx * ux + dy * uy  # Tiến độ dọc đoạn tính bằng mét.
            cross = dx * uy - dy * ux
            self.max_cross_track = max(self.max_cross_track, abs(cross))
        turning = self.phase in ('turn', 'turn_trim')
        braking = self.phase == 'braking'
        stopped = braking and self.wait_still(now)
        finishing_turn = braking and self.after_brake == 'straight'
        turn_error = self.turn_error() if turning or (stopped and finishing_turn) else None
        trimming = (self.phase == 'turn_trim'
                    or (finishing_turn and self.trim_deadline is not None))
        trim_gain_deg = None
        if trimming and stopped:
            trim_gain_deg = round(math.degrees(abs(self.trim_error) - abs(turn_error)), 2)
        self.writer.writerow((*self.telemetry_row(now, cross, turn_error, trimming, trim_gain_deg),
                              *(None,) * len(STOP_COLUMNS), self.replan_count, '', ''))
        if braking:
            if stopped:
                self.finish_brake(now, turn_error, trim_gain_deg)
            return
        if turning:
            self.track_turn(now, turn_error)
            return

        error = wrap(self.target_heading - theta)
        elapsed = now - self.segment_started
        if abs(cross) > MAX_CROSS_TRACK_M or abs(error) > HEADING_LIMIT:
            raise ValueError(f'Lệch tuyến ở đoạn {self.segment} · Ngang {abs(cross):.3f} m, góc {math.degrees(error):+.1f}°.')
        remaining = self.length - along
        vx, vy = self.pose_velocity
        speed = max(0.0, vx * ux + vy * uy)
        braking_distance = max(BRAKE_LEAD_M, min(0.12, speed * (self.pose_age + FORWARD_COAST_S)))
        if remaining <= braking_distance:
            self.brake('next')
        elif elapsed > max(8.0, self.length / 0.08 + 4.0):
            raise ValueError('Đi thẳng quá thời gian cho phép.')
        elif abs(error) >= HEADING_CORRECTION:
            if (self.heading_corrections >= MAX_HEADING_CORRECTIONS
                    or along - self.last_correction_along < MIN_PROGRESS_BETWEEN_CORRECTIONS_M):
                raise ValueError('Xe lại lệch hướng sau khi căn. Đã dừng AUTO.')
            self.heading_corrections += 1
            self.last_correction_along = along
            self.brake('recenter')
            self.report(f'Đoạn {self.segment} · Lệch góc {math.degrees(error):+.1f}°. Đang phanh để căn lại.')
        else:
            pwm = FORWARD_APPROACH_PWM if remaining < 0.20 else FORWARD_PWM
            self.drive(1, min(pwm, NARROW_PWM) if self.narrow else pwm)

    def update_pose(self, pose, stamp, age):
        self.pose_age = age
        if stamp != self.pose_stamp:
            dt = (stamp - self.pose_stamp) / 1e9 if self.pose_stamp is not None else 0.0
            if self.pose is not None and 0.025 <= dt <= POSE_STALE_S:
                self.pose_velocity = tuple((new - old) / dt for new, old in zip(pose[:2], self.pose[:2]))
            else:
                self.pose_velocity = (0.0, 0.0)
            self.pose_stamp = stamp
        self.pose = pose

    def clear_pose(self, reason, *, temporary=False):
        self.pose = self.pose_stamp = None
        self.pose_velocity = (0.0, 0.0)
        if self.token is not None:
            self.abort(f'Mất định vị. Đã dừng AUTO. {reason}')
            self.publish_route([])
        elif self.pending_plan is not None or self.route:
            now = monotonic()
            if temporary and self.preview_wait_until is None:
                self.preview_wait_until = now + PREVIEW_TF_WAIT_S
                self.report(f'Đang chờ định vị mới để giữ tuyến xem trước. {reason}')
            elif not temporary or now >= self.preview_wait_until:
                self.publish_route([])
                self.report(f'Đã bỏ tuyến xem trước do mất định vị. {reason}')
        self.draw_pose(None, reason)

    def poll_pose(self):
        # Hai nhánh TF đều cần mới. /pose xác nhận SLAM thật sự đã xử lý một scan,
        # kể cả khi node còn phát lại map → odom.
        try:
            correction = self.tf.lookup_transform('map', 'odom', Time())
            odometry = self.tf.lookup_transform('odom', 'base_link', Time())
            tf = self.tf.lookup_transform('map', 'base_link', Time())
            now = self.get_clock().now().nanoseconds
            stamp = Time.from_msg(tf.header.stamp).nanoseconds
            age = abs(now - stamp) / 1e9
            stale = []
            for transform in (correction, odometry, tf):
                timestamp = Time.from_msg(transform.header.stamp).nanoseconds
                if timestamp <= 0 or abs(now - timestamp) / 1e9 > POSE_STALE_S:
                    stale.append(f'{transform.header.frame_id} → {transform.child_frame_id}')
            if stale:
                raise PoseDataDelayed(f'TF quá 1 s · {", ".join(stale)}.')
            if self.grid is None:
                raise ValueError('Đang chờ /map.')
            p = tf.transform.translation
            pose = (p.x, p.y, yaw(tf.transform.rotation))
            if not all(map(math.isfinite, pose)):
                raise ValueError('TF có tọa độ không hợp lệ.')

            pending = self.reset_requested_at
            if pending is not None or self.initial_pose_pub.get_subscription_count():
                solution = self.last_slam_pose
                solution_stamp = (Time.from_msg(solution.header.stamp).nanoseconds
                                  if solution is not None else 0)
                if abs(now - solution_stamp) / 1e9 > POSE_STALE_S:
                    raise PoseDataDelayed('Đang chờ kết quả mới từ node định vị.')
                if pending is not None:
                    if solution_stamp <= pending or stamp <= pending:
                        raise ValueError('Đang chờ LiDAR khớp lại với map.')
                    point = solution.pose.pose.position
                    if (math.hypot(p.x - point.x, p.y - point.y) > 0.25
                            or abs(wrap(pose[2] - yaw(solution.pose.pose.orientation))) > math.radians(15)):
                        raise ValueError('Đang chờ TF cập nhật sau khi đặt lại vị trí.')

            # Kiểm tra điểm LiDAR với map gốc. TF mới vẫn có thể chỉ tới sai chỗ
            # nếu xe bị bê đi quá xa vùng tìm kiếm của bộ scan matching.
            points = [(x, y) for x, y, use, _ in self.scan_in_base() if use]
            residual = self.grid.scan_residual(points, pose)
            if residual is None:
                raise ValueError('Chưa đủ điểm LiDAR để kiểm tra vị trí.')
            if residual > self.grid.config['MAX_SCAN_MAP_RESIDUAL_M']:
                raise ValueError(f'Scan lệch map {residual:.2f} m. Bấm Đặt lại vị trí.')
        except TransformException:
            self.clear_pose('Thiếu TF map → odom → base_link.', temporary=True)
            return
        except ValueError as exc:
            self.clear_pose(str(exc), temporary=isinstance(exc, PoseDataDelayed))
            return

        self.reset_requested_at = None
        self.update_pose(pose, stamp, age)
        self.restore_preview()
        self.draw_pose(self.pose)

    def tick(self, *, allow_dock_reset=True):
        started = monotonic()
        previous_tick, self.last_tick_at = self.last_tick_at, started
        try:
            if self.token is not None and previous_tick is not None:
                self.check_control_gap(started - previous_tick)
            for _ in range(8):
                self.ros_executor.spin_once(timeout_sec=0)
            now = monotonic()
            if now >= self.next_pose_poll:
                self.next_pose_poll = now + POSE_POLL_S
                # Gửi dock một lần sau khi DDS đã tìm thấy node định vị.
                if (allow_dock_reset and self.dock_pending and self.grid is not None
                        and self.initial_pose_pub.get_subscription_count()):
                    self.dock_pending = False
                    try:
                        self.reset_location(*self.dock)
                    except ValueError as exc:
                        self.report(str(exc))
                self.poll_pose()
            self.poll_plan()
            if now < self.next_update:
                return
            self.next_update = now + (0.03 if self.token is not None and self.phase == 'turn_trim' else 0.085)
            if self.token is not None:
                if self.recovery is not None:
                    self.recover(now)
                else:
                    self.inputs()
                    self.track(now)  # Chỉ điều khiển khi có phiên và đầu vào hợp lệ.
        except ObstacleStop as exc:
            try:
                self.start_recovery(exc)
            except (ValueError, OSError, csv.Error) as error:
                self.abort(f'Không thể replan. Đã dừng AUTO. {error}')
        except (ValueError, OSError, csv.Error) as exc:
            self.abort(str(exc))
