"""A* theo hướng và rút gọn tuyến qua các cạnh đi được."""

from concurrent.futures import CancelledError
import heapq
import math
from time import perf_counter


DIRECTIONS = ((0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1), (-1, 0), (-1, 1))


def segment_heading(a, b):
    return math.atan2(b[1] - a[1], b[0] - a[0])


def angle_diff(a, b):
    return abs(math.remainder(a - b, math.tau))


class GridSearch:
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
