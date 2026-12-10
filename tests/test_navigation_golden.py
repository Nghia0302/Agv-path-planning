"""Kết quả chuẩn từ 525b811 (GĐ1). Chạy bằng unittest, NumPy và SciPy, không cần ROS."""

from array import array
from concurrent.futures import CancelledError
import json
import math
from pathlib import Path
from types import SimpleNamespace
import unittest


def collect_cases(map_grid, costmap_planner, body_limits, point_body_gap,
                  footprint_cell_gap, wrap, turn_samples):
    width, height, resolution = 40, 30, 0.1
    values = [[100 if col == 20 and 8 <= row <= 20 else 0
               for col in range(width)] for row in range(height)]
    values[2][2] = -1
    message = SimpleNamespace(
        header=SimpleNamespace(frame_id='map'),
        info=SimpleNamespace(
            width=width, height=height, resolution=resolution,
            origin=SimpleNamespace(
                position=SimpleNamespace(x=0.0, y=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))),
        data=array('b', (value for row in values for value in row)))
    grid = map_grid(message)
    costmap = costmap_planner(values, resolution, (0.0, 0.0))
    start, goal = (0.85, 1.45), (3.15, 1.45)
    start_cell, goal_cell = costmap.cell(start), costmap.cell(goal)
    cells = costmap.search(start_cell, goal_cell, 0.0)
    points = [costmap.center(cell) for cell in cells]
    bounds = body_limits()
    endpoints = {
        'free': ((0.65, 2.35), (1.25, 2.35)),
        'across_wall': (start, goal),
        'near_wall': ((1.55, 1.05), (1.55, 1.65)),
        'zero_length': (start, start),
    }
    auto = grid.plan_auto((0.65, 2.55), (1.25, 2.55), 0.0)

    def failure(run):
        try:
            run()
        except (ValueError, CancelledError) as error:
            return [type(error).__name__, str(error)]
        raise AssertionError('Ca kiểm tra phải bị từ chối hoặc bị hủy.')

    cases = {
        'point_body_gap': [point_body_gap(point, bounds)
                           for point in ((0.0, 0.0), (0.45, 0.0), (-0.3, -0.35))],
        'footprint_cell_gap': [
            footprint_cell_gap((0.0, 0.0), angle, bounds, cell, resolution)
            for angle, cell in ((0.0, (0.0, 0.0)), (0.0, (0.4, 0.0)),
                                (math.pi / 4, (0.4, 0.2)), (-math.pi / 6, (-0.4, 0.1)))
        ],
        'wrap': [wrap(angle) for angle in (-3 * math.pi, -math.pi, 0.0, 4.0, math.pi, 9.0)],
        'turn_samples': [turn_samples(delta) for delta in (0.0, -0.08, 0.13)],
        'segment_clearance': {
            key: {'full': grid.segment_clearance(a, b),
                  'capped': grid.segment_clearance(a, b, cap=0.10)}
            for key, (a, b) in endpoints.items()
        },
        'rotation_collision': {
            'open': grid.rotation_collision(start, 0.0, math.pi / 2),
            'wall': grid.rotation_collision((1.75, 1.35), -math.pi / 2, math.pi / 2),
            'map_boundary': grid.rotation_collision((0.05, 0.05), 0.0, -math.pi / 2),
        },
        'search': cells,
        'search_exact_endpoints': costmap.search(start_cell, goal_cell, 0.0, endpoints=(start, goal)),
        'shortcut': costmap.shortcut(points, 0.0),
        'plan_auto': [auto.points, auto.clearances, auto.searches],
        'blocked_goal': failure(lambda: grid.plan_auto(start, (2.05, 1.45), 0.0)),
        'cancelled_search': failure(lambda: costmap.search(start_cell, goal_cell, 0.0, cancelled=lambda: True)),
        'cancelled_shortcut': failure(lambda: costmap.shortcut(points, 0.0, cancelled=lambda: True)),
    }
    return cases


class NavigationGoldenTest(unittest.TestCase):
    def test_same_results_as_stage_one(self):
        from car_nav.planner.clearance import body_limits, footprint_cell_gap, point_body_gap, turn_samples, wrap
        from car_nav.planner.costmap import CostmapPlanner
        from car_nav.planner.grid import MapGrid

        expected = json.loads(Path(__file__).with_name('navigation_golden.json').read_text())
        cases = collect_cases(MapGrid, CostmapPlanner, body_limits, point_body_gap,
                              footprint_cell_gap, wrap, turn_samples)
        cases = json.loads(json.dumps(cases, allow_nan=False))
        for name, result in cases.items():
            with self.subTest(case=name):
                self.assertEqual(result, expected[name])
        self.assertEqual(cases.keys(), expected.keys())


if __name__ == '__main__':
    unittest.main()
