"""Đối chiếu tuyến AUTO trên map đã lưu, chỉ tính toán và in kết quả."""
from array import array
import argparse
import math
from pathlib import Path
import sys

import numpy as np
from PIL import Image
from nav_msgs.msg import OccupancyGrid
import yaml

WORKSPACE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(WORKSPACE / 'gui'))
from auto_navigation import MapGrid


class NoTurnDebugGrid(MapGrid):
    def turn_ok(self, point, incoming, outgoing):
        # Chỉ phục vụ đối chiếu. Kiểm tra ô lethal và footprint khi đi thẳng vẫn chạy.
        return True


def load_grid(yaml_path):
    path = Path(yaml_path).expanduser().resolve()
    metadata = yaml.safe_load(path.read_text(encoding='utf-8'))
    if metadata.get('mode', 'trinary') != 'trinary':
        raise ValueError('Script đọc map trinary của map_server.')
    with Image.open(path.parent / metadata['image']) as image:
        grayscale = np.asarray(image.convert('L'), dtype=float) / 255
    probability = grayscale if int(metadata['negate']) else 1.0 - grayscale
    # ROS đánh số hàng tăng theo +Y. Dòng đầu của ảnh nằm ở phía trên.
    values = np.where(probability > metadata['occupied_thresh'], 100,
                      np.where(probability < metadata['free_thresh'], 0, -1))[::-1]
    message = OccupancyGrid()
    message.header.frame_id = 'map'
    info = message.info
    info.height, info.width = values.shape
    info.resolution = float(metadata['resolution'])
    info.origin.position.x, info.origin.position.y, yaw = metadata['origin']
    info.origin.orientation.z = math.sin(yaw / 2)
    info.origin.orientation.w = math.cos(yaw / 2)
    message.data = array('b', values.astype(np.int8).tobytes())
    return message


def first_lethal(grid, start, goal):
    for cell in grid.cells_on_line(start, goal):
        row, col = cell
        if not (0 <= row < grid.height and 0 <= col < grid.width):
            return f'ra ngoài map tại hàng {row}, cột {col}'
        if not grid.lethal[cell]:
            continue
        x, y = grid.center(cell)
        kind = 'chưa quét' if grid.unknown[cell] else 'vật cản' if grid.obstacles[cell] else 'vùng đệm'
        details = f'{kind} · ({x:+.3f}, {y:+.3f}) m · hàng {row}, cột {col}'
        if kind == 'vùng đệm':
            occupied = np.argwhere(grid.obstacles)
            if occupied.size:
                nearest = tuple(occupied[np.argmin(((occupied - cell) ** 2).sum(axis=1))])
                px, py = grid.center(nearest)
                separation = math.dist((x, y), (px, py))
                if separation <= grid.distance[cell] + 1e-9:
                    return details + (f' · vật cản gần nhất ({px:+.3f}, {py:+.3f}) m'
                                      f' cách {separation:.3f} m')
            details += f' · cách biên map {grid.distance[cell]:.3f} m'
        return details
    return 'không có ô lethal trên đường tâm'


def route_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def debug_routes(message, start, goal, heading):
    baseline = MapGrid(message)
    no_cost = MapGrid(message)
    no_cost.cost.fill(0)
    no_turn = NoTurnDebugGrid(message)
    print(f'Đường thẳng {math.dist(start, goal):.3f} m')
    print('Lethal đầu tiên:', first_lethal(baseline, start, goal))
    heading_to_goal = math.atan2(goal[1] - start[1], goal[0] - start[0])
    print('Xoay sang hướng đường thẳng:', 'đủ chỗ' if baseline.turn_ok(start, heading, heading_to_goal) else 'bị chặn')
    print('Footprint trên đoạn thẳng:', baseline.footprint_collision(start, heading_to_goal, math.dist(start, goal)))
    results = {}
    for name, grid in (('Hiện tại', baseline), ('Không cost mềm', no_cost), ('Không turn_ok', no_turn)):
        try:
            points = grid.route(start, goal, heading)
        except ValueError as exc:
            print(f'{name}: {exc}')
            results[name] = None
            continue
        results[name] = points
        cost = sum(baseline.line_cost(a, b) for a, b in zip(points, points[1:]))
        status = 'qua' if baseline.path_clear(points, heading) else 'bị chặn'
        print(f'{name}: {route_length(points):.3f} m | cost theo map gốc {cost:.3f}'
              f' | {len(points)} waypoint | kiểm tra thực thi: {status}'
              f' | {grid.last_plan["elapsed_ms"]:.0f} ms')
        print('  ' + ' → '.join(f'({x:+.3f}, {y:+.3f})' for x, y in points))
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map_yaml')
    parser.add_argument('--start', type=float, nargs=2, required=True, metavar=('X', 'Y'))
    parser.add_argument('--goal', type=float, nargs=2, required=True, metavar=('X', 'Y'))
    parser.add_argument('--yaw-deg', type=float, required=True, help='Hướng mũi xe theo frame map')
    args = parser.parse_args()
    if not all(map(math.isfinite, (*args.start, *args.goal, args.yaw_deg))):
        parser.error('X, Y và góc phải hữu hạn.')
    debug_routes(load_grid(args.map_yaml), tuple(args.start), tuple(args.goal), math.radians(args.yaw_deg))


if __name__ == '__main__':
    main()
