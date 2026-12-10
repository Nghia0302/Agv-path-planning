"""Đối chiếu /scan_live với bản đồ trinary đang dùng cho AMCL."""

import argparse
from collections import deque
from dataclasses import dataclass
import hashlib
from io import BytesIO
import json
import math
from pathlib import Path
from time import monotonic
import tomllib

import numpy as np
from PIL import Image, PngImagePlugin
from scipy.ndimage import label
from scipy.spatial import cKDTree
import yaml


DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'map_tools.toml'
VALUES = (0, 205, 254)
CONNECTIVITY = np.ones((3, 3), dtype=bool)


def load_config(path):
    with path.open('rb') as stream:
        cfg = tomllib.load(stream)
    check, learn = cfg['check'], cfg['learn']
    for values in (check, learn):
        if any(type(value) not in (int, float) or not math.isfinite(value) or value <= 0
               for value in values.values()):
            raise ValueError('Các thông số phải là số hữu hạn dương.')
    for keys, values in (
        (('scans', 'ghost_min_scans', 'zoom', 'report_clusters'), check),
        (('min_positions', 'yellow_min_scans', 'min_wall_cells', 'wall_thickness_cells',
          'max_fill_gap_cells'), learn),
    ):
        if any(type(values[key]) is not int for key in keys):
            raise ValueError('Số scan, số cụm, số ô và hệ số phóng phải là số nguyên.')
    if not (check['match_m'] < check['missing_wall_m'] < check['ghost_no_hit_m']
            and check['ghost_min_scans'] <= check['scans']
            and learn['min_positions'] >= 2 and learn['yellow_min_scans'] <= check['scans']):
        raise ValueError('Kiểm tra thứ tự các ngưỡng khoảng cách và số scan/vị trí.')
    return cfg


@dataclass
class MapImage:
    source: Path
    image: Path
    metadata: dict
    cells: np.ndarray  # Hàng 0 là phía dưới map, như thứ tự OccupancyGrid.

    @property
    def resolution(self):
        return float(self.metadata['resolution'])

    @property
    def origin(self):
        return tuple(self.metadata['origin'])

    @property
    def fingerprint(self):
        geometry = [self.cells.shape, self.resolution, self.origin]
        return hashlib.sha256(json.dumps(geometry).encode() + self.cells.tobytes()).hexdigest()

    def rotation(self):
        angle = self.origin[2]
        c, s = math.cos(angle), math.sin(angle)
        return np.array([[c, -s], [s, c]])

    def local(self, world):
        return (np.asarray(world) - self.origin[:2]) @ self.rotation()

    def world(self, local):
        return np.asarray(local) @ self.rotation().T + self.origin[:2]

    def centers(self, rc):
        return self.world((np.asarray(rc)[..., ::-1] + 0.5) * self.resolution)


def load_map(source):
    source = source.resolve()
    data = yaml.safe_load(source.read_text(encoding='utf-8'))
    if not isinstance(data, dict):
        raise ValueError('YAML bản đồ cần chứa metadata dạng key/value.')
    if data.get('mode', 'trinary') != 'trinary' or data.get('negate', 0) != 0:
        raise ValueError('Cần map trinary với negate=0.')
    if (len(data['origin']) != 3 or not all(map(math.isfinite, data['origin']))
            or not math.isfinite(data['resolution']) or data['resolution'] <= 0):
        raise ValueError('Origin hoặc resolution của map không hợp lệ.')
    free, occupied = data['free_thresh'], data['occupied_thresh']
    if not 0 <= free < occupied <= 1:
        raise ValueError('Ngưỡng trinary trong YAML không hợp lệ.')
    image = (source.parent / data['image']).resolve()
    with Image.open(image) as loaded:
        if loaded.mode != 'L' or image.suffix.lower() != '.pgm':
            raise ValueError('Cần ảnh PGM grayscale 8-bit.')
        gray = np.asarray(loaded)[::-1]
    probability = (255 - gray) / 255.0
    cells = np.select((probability > occupied, probability < free), (0, 254), default=205)
    return MapImage(source, image, data, cells.astype(np.uint8))


def clusters(mask):
    groups, _ = label(mask, structure=CONNECTIVITY)
    sizes = np.bincount(groups.ravel())
    return [np.argwhere(groups == i) for i in np.argsort(-sizes) if i]


def png_bytes(grid, rgb, zoom):
    height, width = grid.cells.shape
    img = Image.fromarray(rgb[::-1]).resize((width * zoom, height * zoom), Image.Resampling.NEAREST)
    meta = PngImagePlugin.PngInfo()
    meta.add_text('map_origin', json.dumps(grid.origin))
    meta.add_text('map_resolution_m_per_pixel', str(grid.resolution / zoom))
    meta.add_text('source_zoom', str(zoom))
    meta.add_text('source_map_sha256', grid.fingerprint)
    stream = BytesIO()
    img.save(stream, 'PNG', pnginfo=meta)
    return stream.getvalue()


def write_outputs(outputs):
    # Dùng chế độ x và chỉ gỡ các file mới của chính lần chạy nếu ghi lỗi.
    if len({p.resolve() for p, _ in outputs}) != len(outputs):
        raise ValueError('Các đường dẫn đầu ra phải khác nhau.')
    created = []
    try:
        for path, payload in outputs:
            with path.open('xb') as stream:
                created.append(path)
                stream.write(payload)
    except BaseException:
        for path in reversed(created):
            path.unlink(missing_ok=True)
        raise


def yaw(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def tf_pose(transform):
    t = transform.transform
    return (t.translation.x, t.translation.y, yaw(t.rotation))


def check_live_map(grid, msg):
    info = msg.info
    p = info.origin.position
    orientation = info.origin.orientation
    if (msg.header.frame_id != 'map'
            or (info.height, info.width) != grid.cells.shape
            or not math.isclose(info.resolution, grid.resolution, rel_tol=1e-6)
            or not np.allclose((p.x, p.y, yaw(orientation)), grid.origin, rtol=0, atol=1e-6)):
        raise ValueError('Hình học /map trên Pi khác YAML đã chọn.')
    live = np.asarray(msg.data).reshape(grid.cells.shape)
    expected = np.select((grid.cells == 0, grid.cells == 254), (100, 0), default=-1)
    if not np.array_equal(live, expected):
        raise ValueError('Nội dung /map trên Pi khác PGM đã chọn. Kiểm tra yaml_filename của map_server.')


def collect(grid, settings):
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init(args=[])
    node = rclpy.create_node('map_check')
    tf = Buffer()
    listener = TransformListener(tf, node)
    pending = deque(maxlen=2 * settings['scans'])
    live = checked = None

    def on_map(message):
        nonlocal live
        live = message

    node.create_subscription(OccupancyGrid, '/map', on_map,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(LaserScan, '/scan_live',
                             lambda msg: pending.append((monotonic(), msg)),
                             qos_profile_sensor_data)
    samples = []
    previous_stamp = None
    skipped = 0
    try:
        end = monotonic() + settings['timeout_s']
        while monotonic() < end and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if live is None:
                continue
            if live is not checked:
                check_live_map(grid, live)
                checked = live
            while pending:
                received, scan = pending[0]
                stamp = Time.from_msg(scan.header.stamp)
                if stamp.nanoseconds <= 0 or (previous_stamp is not None and stamp <= previous_stamp):
                    pending.popleft()
                    continue
                try:
                    laser_tf = tf.lookup_transform('map', scan.header.frame_id, stamp)
                    map_base = tf.lookup_transform('map', 'base_link', stamp)
                    odom_base = tf.lookup_transform('odom', 'base_link', stamp)
                except TransformException:
                    if monotonic() - received < settings['tf_wait_s']:
                        break
                    pending.popleft()
                    skipped += 1
                    continue
                pending.popleft()
                previous_stamp = stamp
                distances = np.asarray(scan.ranges, dtype=float)
                valid = np.isfinite(distances) & (distances >= scan.range_min) & (distances <= scan.range_max)
                if not valid.any():
                    continue
                map_pose, odom_pose = tf_pose(map_base), tf_pose(odom_base)
                if not samples:
                    station, odom_start = map_pose, odom_pose
                for current, initial in ((map_pose, station), (odom_pose, odom_start)):
                    angle = abs(math.remainder(current[2] - initial[2], math.tau))
                    if (math.dist(current[:2], initial[:2]) > settings['max_stationary_xy_m']
                            or math.degrees(angle) > settings['max_stationary_yaw_deg']):
                        raise ValueError('Pose thay đổi trong lúc đo. Giữ xe đứng yên, đợi AMCL ổn định rồi đo lại.')

                angle = scan.angle_min + np.flatnonzero(valid) * scan.angle_increment
                xy = distances[valid, None] * np.column_stack((np.cos(angle), np.sin(angle)))
                x, y, q = laser_tf.transform.translation.x, laser_tf.transform.translation.y, laser_tf.transform.rotation
                # Hai trục đầu của phép quay 3D, chiếu về mặt phẳng XY của map.
                planar = np.array([[1-2*(q.y*q.y+q.z*q.z), 2*(q.x*q.y+q.w*q.z)],
                                   [2*(q.x*q.y-q.w*q.z), 1-2*(q.x*q.x+q.z*q.z)]])
                samples.append((grid.local((x, y)), grid.local(xy @ planar + (x, y))))
                if len(samples) == settings['scans']:
                    return station, samples, skipped
        raise ValueError(f'Chỉ thu được {len(samples)}/{settings["scans"]} scan khớp TF; '
                         f'bỏ {skipped} scan thiếu TF. Kiểm tra /map và /scan_live trên Pi.')
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()


def distance_to_squares(points, sites, radius):
    # Dùng tâm tìm ứng viên, rồi đo đúng tới cạnh/miền của ô vuông.
    # Mọi ứng viên có thể tốt hơn đều nằm trong khoảng cách tâm đã biết + bán kính ô.
    if not len(sites):
        return np.full(len(points), np.inf)
    tree = cKDTree(sites)
    distance, _ = tree.query(points)
    half_diagonal = radius * math.sqrt(2)
    neighbors = tree.query_ball_point(points, distance + half_diagonal)
    return np.fromiter(
        (np.linalg.norm(np.maximum(np.abs(sites[indices] - point) - radius, 0.0), axis=1).min()
         for point, indices in zip(points, neighbors)),
        dtype=float, count=len(points),
    )


def ray_cells(origin, target, shape, step, settings):
    # Duyệt tia trong lưới từ LiDAR đến trước điểm trả về. Bỏ tia tiếp xúc góc ô.
    x, y = origin
    dx, dy = target - origin
    length = math.hypot(dx, dy)
    end = length - settings['ray_end_margin_m']
    if end <= 0:
        return
    dx, dy = dx / length, dy / length
    rows, cols = shape
    start = 0.0
    for p, d, high in ((x, dx, cols * step), (y, dy, rows * step)):
        if abs(d) < 1e-12:
            if (not 0 <= p < high
                    or abs(p / step - round(p / step)) < 1e-9):
                return
        else:
            entry, exit = sorted((-p/d, (high-p)/d))
            start, end = max(start, entry), min(end, exit)
    if start >= end:
        return
    # Lấy chỉ mục ô đầu bên trong biên, tránh sai số ngay tại đường lưới.
    epsilon = step * 1e-9
    col = math.floor((x + dx*(start + epsilon)) / step)
    row = math.floor((y + dy*(start + epsilon)) / step)
    sx, sy = int(dx > 0) - int(dx < 0), int(dy > 0) - int(dy < 0)
    tx = ((col + (sx > 0))*step - x) / dx if sx else math.inf
    ty = ((row + (sy > 0))*step - y) / dy if sy else math.inf
    stepx, stepy = step/abs(dx) if sx else math.inf, step/abs(dy) if sy else math.inf
    while 0 <= col < cols and 0 <= row < rows and start < end:
        stop = min(tx, ty, end)
        if stop - start >= settings['ray_in_cell_m']:
            yield row, col
        if tx <= ty + epsilon:
            col += sx
            tx += stepx
        if ty <= stop + epsilon:
            row += sy
            ty += stepy
        start = stop


def compare(grid, samples, settings):
    occupied = grid.cells == 0
    occupied_rc = np.argwhere(occupied)
    step = grid.resolution
    obstacle_centers = (occupied_rc[:, ::-1] + 0.5) * step
    all_points = np.concatenate([points for _, points in samples])
    distances = distance_to_squares(all_points, obstacle_centers, step / 2)
    obstacle_to_scan = distance_to_squares(obstacle_centers, all_points, step / 2)
    green = np.zeros_like(occupied)
    near = np.zeros_like(occupied)
    green[occupied] = obstacle_to_scan <= settings['match_m']
    near[occupied] = obstacle_to_scan <= settings['ghost_no_hit_m']
    through = np.zeros(grid.cells.shape, dtype=np.int32)
    yellow = np.zeros_like(through)
    out_of_map = 0
    offset = 0
    rows, cols = occupied.shape
    for origin, points in samples:
        crossed = {cell for point in points for cell in ray_cells(origin, point, occupied.shape, step, settings)
                   if occupied[cell]}
        for cell in crossed:
            through[cell] += 1
        far = points[distances[offset:offset + len(points)] > settings['missing_wall_m']]
        offset += len(points)
        rc = np.floor(far[:, ::-1] / step).astype(int)
        inside = (rc[:, 0] >= 0) & (rc[:, 0] < rows) & (rc[:, 1] >= 0) & (rc[:, 1] < cols)
        out_of_map += int((~inside).sum())
        for row, col in np.unique(rc[inside], axis=0):
            yellow[row, col] += 1
    red = occupied & ~near & (through >= settings['ghost_min_scans'])
    return green, red, yellow, near, distances, out_of_map


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map', type=Path, help='YAML của map đang chạy trên Pi')
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--output', type=Path, default=Path('map_check.png'),
                        help='Ảnh PNG; JSON bằng chứng nằm cạnh ảnh')
    args = parser.parse_args()
    try:
        settings = load_config(args.config)['check']
        grid = load_map(args.map)
        if args.output.suffix.lower() != '.png':
            raise ValueError('Đường dẫn đầu ra cần đuôi .png.')
        print(f'Giữ STOP. Đang tìm {settings["scans"]} scan hợp lệ với đúng map đang chạy.', flush=True)
        station, samples, skipped = collect(grid, settings)
        green, red, yellow, near, distances, outside = compare(grid, samples, settings)
        rgb = np.repeat(grid.cells[:, :, None], 3, axis=2)
        rgb[grid.cells == 205] = (110, 116, 122)
        rgb[green] = (28, 190, 95)
        rgb[red] = (225, 46, 56)
        rgb[yellow > 0] = (255, 198, 0)
        evidence = dict(schema=1, map_sha256=grid.fingerprint, station=station, scans=len(samples),
                        red=np.argwhere(red).tolist(), near=np.argwhere(near).tolist(),
                        yellow=[[int(r), int(c), int(yellow[r, c])] for r, c in np.argwhere(yellow)])
        report = args.output.with_suffix('.json')
        write_outputs(((args.output, png_bytes(grid, rgb, settings['zoom'])),
                       (report, json.dumps(evidence, indent=2).encode() + b'\n')))
        print(f'{len(samples)} scan; bỏ {skipped} thiếu TF. Điểm vàng ngoài ảnh: {outside}.')
        if np.isfinite(distances).any():
            print(f'Khoảng cách điểm scan tới ô vật cản gần nhất: '
                  f'trung vị {np.median(distances):.3f} m, P95 {np.percentile(distances, 95):.3f} m.')
        print(f'Ô xanh={green.sum()}, ô đỏ={red.sum()}, ô vàng={np.count_nonzero(yellow)}.')
        for name, mask in (('đỏ', red), ('vàng', yellow > 0)):
            for group in clusters(mask)[:settings['report_clusters']]:
                points = grid.centers(group)
                x, y = points.mean(axis=0)
                mins, maxs = points.min(axis=0), points.max(axis=0)
                print(f'Cụm {name}: {len(group)} ô, tâm ({x:.3f}, {y:.3f}) m; '
                      f'X={mins[0]:.3f}…{maxs[0]:.3f}, Y={mins[1]:.3f}…{maxs[1]:.3f} m.')
        print(f'Ảnh {args.output} · Bằng chứng {report}')
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.exit(1, f'{exc}\n')


if __name__ == '__main__':
    main()
