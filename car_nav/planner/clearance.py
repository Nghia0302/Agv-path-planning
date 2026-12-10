"""Hình học thân xe và khoảng hở lúc tiến hoặc xoay."""

import math

import numpy as np

from ..settings import FRONT_M, LEFT_M, REAR_M, RIGHT_M, ROUTE_MIN_CLEARANCE_M, TURN_CLEARANCE_M, TURN_STEP_RAD


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def body_limits(extra=0.0):
    return FRONT_M + extra, REAR_M + extra, LEFT_M + extra, RIGHT_M + extra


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


class FootprintClearance:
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
