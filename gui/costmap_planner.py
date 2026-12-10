"""Costmap theo khoảng cách và A* 8 hướng cho GUI."""

from concurrent.futures import CancelledError
import heapq
import json
import math
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.ndimage import distance_transform_edt, label


CONFIG = json.loads((Path(__file__).resolve().parents[1] / 'config/navigation' / 'costmap_config.json').read_text(encoding='utf-8'))
DIRECTIONS = ((0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1), (-1, 0), (-1, 1))


def segment_heading(a, b):
    return math.atan2(b[1] - a[1], b[0] - a[0])


def angle_diff(a, b):
    return abs(math.remainder(a - b, math.tau))


class CostmapPlanner:
    def __init__(self, occupancy, resolution, origin, config=None):
        self.raw = np.asarray(occupancy)
        self.height, self.width = self.raw.shape
        self.resolution = resolution
        self.x, self.y = origin
        self.config = CONFIG | (config or {})
        cfg = self.config
        inner, outer, margin = (cfg[k] for k in ('R_INSCRIBED', 'R_CIRCUMSCRIBED', 'SAFETY_MARGIN'))
        if not (0 < inner <= outer and margin >= 0 and math.isfinite(outer + margin)):
            raise ValueError('Bán kính hoặc vùng đệm trong cấu hình costmap không hợp lệ.')
        if cfg['UNKNOWN_MODE'] not in ('blocked', 'high_cost'):
            raise ValueError('UNKNOWN_MODE phải là blocked hoặc high_cost.')
        if (cfg['COST_K'] < 0 or cfg['COST_ALPHA'] <= 0 or cfg['UNKNOWN_COST'] < 0
                or cfg['MIN_OBSTACLE_CELLS'] < 1 or cfg['START_SNAP_MAX_M'] < 0
                or not 0 < cfg['TURN_THRESHOLD_DEG'] <= 180):
            raise ValueError('Thông số chi phí, lọc nhiễu hoặc góc xoay không hợp lệ.')

        # Giữ chân ghế nối chéo trong cùng cụm, loại các cụm nhiễu quá nhỏ.
        labels, _ = label(self.raw >= cfg['OCCUPIED_THRESHOLD'], structure=np.ones((3, 3), dtype=int))
        keep = np.bincount(labels.ravel()) >= cfg['MIN_OBSTACLE_CELLS']
        keep[0] = False
        self.obstacles = keep[labels]
        self.unknown = self.raw < 0
        self.distance = self.distance_to(self.obstacles)
        self.lethal = self.obstacles | (self.distance < inner + margin)
        if cfg['UNKNOWN_MODE'] == 'blocked':
            self.lethal |= self.unknown
        # Chỉ lớp lethal loại ô. Lớp mềm làm A* ưu tiên lối rộng hơn.
        self.cost = np.where(
            (self.distance <= outer + margin) & ~self.lethal,
            cfg['COST_K'] * np.exp(-cfg['COST_ALPHA'] * np.maximum(self.distance - inner, 0.0)),
            0.0,
        )
        if cfg['UNKNOWN_MODE'] == 'high_cost':
            self.cost[self.unknown & ~self.lethal] += cfg['UNKNOWN_COST']
        # Quay tại chỗ còn cần vùng đã quan sát xung quanh tâm xe.
        self.turn_clearance = outer + margin
        self.spin = ~self.lethal & (self.distance_to(self.obstacles | self.unknown) >= self.turn_clearance)
        self.turn_angle = math.radians(cfg['TURN_THRESHOLD_DEG'])
        self.free_before = int(np.count_nonzero(~self.obstacles & ~self.unknown))
        self.free_after = int(np.count_nonzero(~self.lethal & ~self.unknown))
        self.last_plan = {}

    def distance_to(self, blocked):
        # Đệm biên bản đồ để không chọn tâm xe sát vùng nằm ngoài lưới.
        return distance_transform_edt(np.pad(~blocked, 1, constant_values=False),
                                      sampling=self.resolution)[1:-1, 1:-1]

    def debug_costmap(self):
        return {
            'distance_m': self.distance.copy(), 'lethal': self.lethal.copy(),
            'cost': self.cost.copy(), 'spin': self.spin.copy(), 'unknown': self.unknown.copy(),
            'obstacles': self.obstacles.copy(),
            'resolution': self.resolution, 'origin': (self.x, self.y),
            'free_before': self.free_before, 'free_after': self.free_after,
            'last_plan': self.last_plan.copy(),
        }

    def cell(self, point):
        return (math.floor((point[1] - self.y) / self.resolution),
                math.floor((point[0] - self.x) / self.resolution))

    def center(self, cell):
        row, col = cell
        return (self.x + (col + 0.5) * self.resolution, self.y + (row + 0.5) * self.resolution)

    def contains(self, point):
        return (self.x <= point[0] < self.x + self.width * self.resolution
                and self.y <= point[1] < self.y + self.height * self.resolution)

    def walkable(self, row, col):
        return 0 <= row < self.height and 0 <= col < self.width and not self.lethal[row, col]

    def locate_start(self, start):
        if self.contains(start) and self.spin[self.cell(start)]:
            return start
        limit = self.config['START_SNAP_MAX_M']
        x, y = start
        if not (self.x - limit <= x <= self.x + self.width * self.resolution + limit
                and self.y - limit <= y <= self.y + self.height * self.resolution + limit):
            raise ValueError('Vị trí TF nằm ngoài bản đồ và quá xa để tìm điểm bắt đầu gần nhất.')
        row, col = self.cell(start)
        reach = math.ceil(limit / self.resolution) + 1
        candidates = (self.center((r, c))
                      for r in range(max(0, row - reach), min(self.height, row + reach + 1))
                      for c in range(max(0, col - reach), min(self.width, col + reach + 1)) if self.spin[r, c])
        candidate = min(candidates, key=lambda p: math.dist(start, p), default=None)
        if candidate is None or math.dist(start, candidate) > limit:
            raise ValueError(f'Vị trí xe thiếu chỗ xoay. Không tìm được ô tự do gần hơn {limit:.2f} m.')
        return candidate

    def cells_on_line(self, a, b):
        # Supercover kiểu Bresenham dùng phần lẻ của tọa độ thật. Nếu đường
        # chạm đúng góc lưới, kiểm tra cả hai ô cạnh để tránh cắt góc.
        rx, ry = (a[0] - self.x) / self.resolution, (a[1] - self.y) / self.resolution
        dx, dy = (b[0] - a[0]) / self.resolution, (b[1] - a[1]) / self.resolution
        col, row = math.floor(rx), math.floor(ry)
        end_row, end_col = self.cell(b)
        sx = (dx > 0) - (dx < 0)
        sy = (dy > 0) - (dy < 0)
        tx = (col + (sx > 0) - rx) / dx if sx else math.inf
        ty = (row + (sy > 0) - ry) / dy if sy else math.inf
        step_x = abs(1 / dx) if sx else math.inf
        step_y = abs(1 / dy) if sy else math.inf
        edge_x = not sx and math.isclose(rx, round(rx), abs_tol=1e-9, rel_tol=0)
        edge_y = not sy and math.isclose(ry, round(ry), abs_tol=1e-9, rel_tol=0)
        while True:
            yield row, col
            if edge_x:
                yield row, col - 1
            if edge_y:
                yield row - 1, col
            if edge_x and edge_y:
                yield row - 1, col - 1
            if (row, col) == (end_row, end_col):
                return
            # Khi đầu cuối nằm đúng biên, chỉ bước tới hàng/cột còn thiếu.
            next_x = tx if col != end_col else math.inf
            next_y = ty if row != end_row else math.inf
            if math.isclose(next_x, next_y, abs_tol=1e-10, rel_tol=0):
                yield row, col + sx
                yield row + sy, col
                col, row = col + sx, row + sy
                tx, ty = tx + step_x, ty + step_y
            elif next_x < next_y:
                col, tx = col + sx, tx + step_x
            else:
                row, ty = row + sy, ty + step_y

    def line_cost(self, a, b):
        cells = tuple(dict.fromkeys(self.cells_on_line(a, b)))
        if not all(self.walkable(*cell) for cell in cells):
            return math.inf
        return math.dist(a, b) * (1 + sum(self.cost[cell] for cell in cells) / len(cells))

    def turn_ok(self, point, incoming, outgoing):
        return angle_diff(incoming, outgoing) < self.turn_angle or bool(self.spin[self.cell(point)])

    def edge_clear(self, a, b):
        return self.contains(a) and self.contains(b) and math.isfinite(self.line_cost(a, b))

    def path_clear(self, points, heading=None):
        incoming = heading
        for a, b in zip(points, points[1:]):
            if a == b:
                continue
            if not self.edge_clear(a, b):
                return False
            outgoing = segment_heading(a, b)
            if incoming is not None and not self.turn_ok(a, incoming, outgoing):
                return False
            incoming = outgoing
        return True

    def search(self, start, goal, heading, *, endpoints=None, cancelled=None):
        target_r, target_c = goal

        def point(cell):
            # Nối đúng pose thực và đích nhập, kể cả khi không trùng tâm ô.
            if cell == start:
                return endpoints[0]
            if cell == goal:
                return endpoints[1]
            return self.center(cell)

        def heuristic(row, col):
            dr, dc = abs(target_r - row), abs(target_c - col)
            # Đo tới tọa độ đích thật nếu chiều dài cạnh đầu/cuối khác lưới.
            if endpoints is not None:
                return math.dist(point((row, col)), endpoints[1])
            return (max(dr, dc) + (math.sqrt(2) - 1) * min(dr, dc)) * self.resolution

        initial = (*start, -1)
        frontier = [(heuristic(*start), 0.0, initial)]
        scores = {initial: 0.0}
        parents = {initial: None}
        edges = {}
        while frontier:
            if cancelled is not None and cancelled():
                raise CancelledError
            _, score, current = heapq.heappop(frontier)
            if score != scores[current]:
                continue
            row, col, facing = current
            if (row, col) == goal:
                cells = []
                while current is not None:
                    cells.append(current[:2])
                    current = parents[current]
                return cells[::-1]
            incoming = heading if facing == -1 else facing * math.pi / 4
            a = point((row, col)) if endpoints is not None else None
            if endpoints is not None and facing != -1:
                dr, dc = DIRECTIONS[facing]
                incoming = segment_heading(point((row - dr, col - dc)), a)
            for direction, (dr, dc) in enumerate(DIRECTIONS):
                nr, nc = row + dr, col + dc
                if not self.walkable(nr, nc):
                    continue
                if dr and dc and not (self.walkable(row + dr, col) and self.walkable(row, col + dc)):
                    continue
                if endpoints is not None:
                    b = point((nr, nc))
                    edge = (row, col, nr, nc)
                    if edge not in edges:
                        edges[edge] = self.edge_clear(a, b)
                    if not edges[edge] or (incoming is not None and not self.turn_ok(a, incoming, segment_heading(a, b))):
                        continue
                    step = math.dist(a, b)
                else:
                    if (incoming is not None and not self.spin[row, col]
                            and angle_diff(incoming, direction * math.pi / 4) >= self.turn_angle):
                        continue
                    step = self.resolution * (math.sqrt(2) if dr and dc else 1)
                value = score + step * (1 + (self.cost[row, col] + self.cost[nr, nc]) / 2)
                state = (nr, nc, direction)
                if value < scores.get(state, math.inf):
                    scores[state], parents[state] = value, current
                    heapq.heappush(frontier, (value + heuristic(nr, nc), value, state))
        raise ValueError('A* không tìm thấy tuyến qua các ô đã quét có đủ chỗ đổi hướng.')

    def shortcut(self, points, heading, *, cancelled=None):
        # Chỉ cắt góc khi không đi qua lethal, không tăng đáng kể chi phí
        # và hai đầu đoạn mới vẫn đủ chỗ đổi hướng.
        cumulative = [0.]
        for a, b in zip(points, points[1:]):
            cumulative.append(cumulative[-1] + self.line_cost(a, b))
        result = [points[0]]
        index = 0
        while index < len(points) - 1:
            for end in range(len(points) - 1, index, -1):
                if cancelled is not None and cancelled():
                    raise CancelledError
                a, b = points[index], points[end]
                turn = segment_heading(a, b)
                if end + 1 < len(points) and not self.turn_ok(b, turn, segment_heading(b, points[end + 1])):
                    continue
                if (self.line_cost(a, b) <= cumulative[end] - cumulative[index] + 0.025
                        and self.path_clear((a, b), heading)):
                    break
            else:
                return points
            result.append(b)
            heading = turn
            index = end
        return result

    def route(self, start, goal, heading=None):
        t0 = perf_counter()
        self.last_plan = {'length_m': None, 'snapped_from': None}
        try:
            if not all(math.isfinite(v) for v in (*start, *goal)):
                raise ValueError('Tọa độ phải là số hữu hạn.')
            if not self.contains(goal) or not self.spin[self.cell(goal)]:
                raise ValueError('Đích nằm ngoài map hoặc thiếu khoảng trống để xoay khi đến.')
            planned_start = self.locate_start(start)
            if planned_start != start:
                self.last_plan['snapped_from'] = start
            if goal == planned_start:
                route = [goal]
            else:
                cells = self.search(self.cell(planned_start), self.cell(goal), heading)
                centers = [self.center(cell) for cell in cells]
                points = [planned_start, *centers[1:-1], goal]
                # Với đích nằm sát ranh ô, giữ tâm ô nối đầu/cuối nếu
                # đoạn nối trực tiếp chạm lethal từ tọa độ lẻ của người dùng.
                if not self.path_clear(points, heading):
                    joined = [planned_start, *centers, goal]
                    points = [p for i, p in enumerate(joined) if i == 0 or p != joined[i - 1]]
                if not self.path_clear(points, heading):
                    raise ValueError('Không nối được tọa độ thực với tuyến trên lưới.')
                route = self.shortcut(points, heading)
            self.last_plan['length_m'] = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
            return route
        finally:
            self.last_plan['elapsed_ms'] = (perf_counter() - t0) * 1000
