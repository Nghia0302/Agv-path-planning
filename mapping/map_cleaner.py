"""Bỏ cụm nhỏ khỏi OccupancyGrid, phục vụ planner hoặc xuất map tĩnh."""
import argparse
from array import array
from copy import deepcopy
from math import atan2
from pathlib import Path
import sys
from time import monotonic

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.utilities import remove_ros_args
from scipy.ndimage import binary_dilation, label
import yaml


CONFIG = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config' / 'cleaning.yaml').read_text(encoding='utf-8'))
MAP_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def clean_map(grid):
    """Chỉ xóa cụm nhỏ tách rời trong vùng đã quét. Cạnh và tường 1 ô giữ nguyên."""
    info = grid.info
    raw = np.asarray(grid.data, dtype=np.int8).reshape(info.height, info.width)
    if not raw.size:
        raise ValueError('Map rỗng.')
    threshold = CONFIG['OCCUPIED_THRESHOLD']
    if not 1 <= CONFIG['MIN_ISOLATED_CELLS'] or not 1 <= threshold <= 100:
        raise ValueError('Kiểm tra ngưỡng occupied và MIN_ISOLATED_CELLS trong cleaning.yaml.')
    connectivity = np.ones((3, 3), dtype=bool)
    groups, count = label(raw >= threshold, structure=connectivity)
    sizes = np.bincount(groups.ravel(), minlength=count + 1)
    small = sizes < CONFIG['MIN_ISOLATED_CELLS']
    # Cụm ở biên hoặc sát vùng chưa quét có thể là phần tường mới nhìn thấy.
    protected = binary_dilation(raw < 0, structure=connectivity, border_value=1)
    small[np.unique(groups[protected])] = False
    small[0] = False
    clean = raw.copy()
    clean[small[groups]] = 0
    result = deepcopy(grid)
    result.data = array('b', clean.ravel().tobytes())
    return result


def save_map(grid, output):
    info = grid.info
    output = Path(output).expanduser()
    image_path = output.with_name(output.name + '.pgm')
    yaml_path = output.with_name(output.name + '.yaml')
    cells = np.asarray(grid.data, dtype=np.int8).reshape(info.height, info.width)
    pixels = np.full(cells.shape, 128, dtype=np.uint8)  # Mức xám luôn nằm trong vùng unknown.
    pixels[(cells >= 0) & (cells <= CONFIG['FREE_THRESHOLD'])] = 254
    pixels[cells >= CONFIG['OCCUPIED_THRESHOLD']] = 0
    p, q = info.origin.position, info.origin.orientation
    yaw = atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
    metadata = dict(image=image_path.name, mode='trinary', resolution=float(info.resolution),
                    origin=[p.x, p.y, yaw], negate=0, occupied_thresh=0.65, free_thresh=0.196)
    payload = f'P5\n{info.width} {info.height}\n255\n'.encode() + pixels[::-1].tobytes()
    output.parent.mkdir(parents=True, exist_ok=True)
    created = []
    try:
        # Chế độ x giữ map cũ và chỉ công bố YAML sau khi ảnh đã ghi xong.
        for path, data in ((image_path, payload), (yaml_path, yaml.safe_dump(metadata).encode())):
            with path.open('xb') as stream:
                created.append(path)
                stream.write(data)
    except OSError:
        for path in reversed(created):
            path.unlink()
        raise
    return yaml_path


class MapCleaner(Node):
    def __init__(self, topic, save=None):
        super().__init__('map_cleaner')
        if save is None and self.resolve_topic_name(topic) == self.resolve_topic_name('/map'):
            raise ValueError('Map cleaner chạy liên tục cần topic đầu vào khác /map.')
        self.save = save
        self.saved = None
        self.publisher = self.create_publisher(OccupancyGrid, '/map', MAP_QOS) if save is None else None
        self.create_subscription(OccupancyGrid, topic, self.on_map, MAP_QOS)

    def on_map(self, grid):
        clean = clean_map(grid)
        if self.save is not None:
            self.saved = save_map(clean, self.save)
            removed = sum(old != new for old, new in zip(grid.data, clean.data))
            self.get_logger().info(f'Đã lưu {self.saved}, xóa {removed} ô vật cản cô lập.')
        else:
            self.publisher.publish(clean)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', help='Topic OccupancyGrid; mặc định /map_raw hoặc /map khi lưu')
    parser.add_argument('--save', metavar='BASENAME', help='Lưu cặp .pgm/.yaml rồi thoát')
    parser.add_argument('--timeout', type=float, default=10.0, help='Thời gian chờ /map khi lưu')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = MapCleaner(args.input or ('/map' if args.save else '/map_raw'), args.save)
    try:
        if args.save:
            deadline = monotonic() + args.timeout
            while node.saved is None and monotonic() < deadline and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.25)
            if node.saved is None:
                raise RuntimeError('Hết thời gian chờ OccupancyGrid.')
        else:
            rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except (OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f'{exc}\n')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
