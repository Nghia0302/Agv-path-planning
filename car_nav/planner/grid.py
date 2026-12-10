"""Occupancy grid của AUTO, check footprint theo hướng và lập tuyến."""

from copy import copy
from dataclasses import dataclass
import math
from time import perf_counter

import numpy as np
from scipy.ndimage import distance_transform_edt

from ..settings import BRAKE_LEAD_M, ROUTE_MIN_CLEARANCE_M
from .clearance import FootprintClearance
from .costmap import CostmapPlanner


class FootprintBlocked(ValueError):
    def __init__(self, point, reason):
        self.blocking_point = point
        description = f'ô {reason} ({point[0]:+.2f}, {point[1]:+.2f})' if point else reason
        super().__init__(f'Thân xe đang chạm {description}. Kiểm tra map hoặc vị trí xe.')


@dataclass
class AutoPlan:
    points: list
    clearances: tuple
    searches: int
    elapsed_ms: float


class MapGrid(FootprintClearance, CostmapPlanner):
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
