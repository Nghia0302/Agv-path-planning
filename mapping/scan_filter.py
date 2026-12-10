"""Range, speckle và kiểm tra nhiều lượt quét trước khi đưa LaserScan vào SLAM."""
from collections import Counter, deque
from copy import deepcopy
from math import hypot, isfinite, pi
from time import monotonic

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


class ScanFilter(Node):
    def __init__(self):
        super().__init__('scan_filter')
        defaults = dict(input_topic='/scan', map_frame='map', odom_frame='odom',
                        min_range_m=0.15, max_range_m=8.0, speckle_gap_m=0.12,
                        speckle_min_points=2, temporal_cell_m=0.10, temporal_n=2,
                        temporal_k=4, tf_wait_s=0.35, map_tf_max_age_s=1.0)
        self.cfg = {name: self.declare_parameter(name, value).value
                    for name, value in defaults.items()}
        c = self.cfg
        if (not 1 <= c['temporal_n'] <= c['temporal_k']
                or c['speckle_min_points'] < 1 or c['input_topic'] in ('/scan_filtered', '/scan_rejected')
                or not 0 <= c['min_range_m'] < c['max_range_m']
                or min(c['speckle_gap_m'], c['temporal_cell_m'], c['tf_wait_s'], c['map_tf_max_age_s']) <= 0):
            raise ValueError('Tham số scan_filter không hợp lệ.')
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.window = deque(maxlen=c['temporal_k'] - 1)
        self.pending = deque()
        self.frame = None
        self.last_stamp = None
        self.stats = Counter()
        self.filtered = self.create_publisher(LaserScan, '/scan_filtered', qos_profile_sensor_data)
        self.rejected = self.create_publisher(LaserScan, '/scan_rejected', qos_profile_sensor_data)
        self.create_subscription(LaserScan, c['input_topic'], self.enqueue, qos_profile_sensor_data)
        self.create_timer(0.02, self.process_queue)
        self.create_timer(1.0, self.log_counts)

    def enqueue(self, msg):
        if len(self.pending) >= 30:
            self.pending.popleft()
            self.stats['queue'] += 1
        self.pending.append((msg, monotonic()))

    def process_queue(self):
        for _ in range(min(8, len(self.pending))):
            msg, received = self.pending[0]
            stamp = Time.from_msg(msg.header.stamp)
            try:
                odom = self.tf.lookup_transform(self.cfg['odom_frame'], msg.header.frame_id, stamp)
            except TransformException:
                if monotonic() - received < self.cfg['tf_wait_s']:
                    return
                odom = None
            self.pending.popleft()
            transform = None
            if odom is not None:
                try:
                    transform = self.tf.lookup_transform(self.cfg['map_frame'], msg.header.frame_id, stamp)
                    correction = self.tf.lookup_transform(self.cfg['map_frame'], self.cfg['odom_frame'], Time())
                    age = abs(Time.from_msg(correction.header.stamp).nanoseconds - stamp.nanoseconds) / 1e9
                    if age > self.cfg['map_tf_max_age_s']:
                        transform = None
                except TransformException:
                    transform = None
            frame = transform.header.frame_id if transform is not None else (
                odom.header.frame_id if odom is not None else None)
            # Không gộp điểm từ hệ odom với hệ map. Xóa lịch sử khi thời gian nhảy/lidar mất nhịp.
            current = stamp.nanoseconds
            if (self.frame != frame or (self.last_stamp is not None
                    and not 0 < current - self.last_stamp <= 1e9)):
                self.window.clear()
            self.frame, self.last_stamp = frame, current
            self.process_scan(msg, transform if transform is not None else odom)

    def keep_speckles(self, xy, valid, full_circle):
        indices = np.flatnonzero(valid)
        if not indices.size:
            return valid.copy()
        next_to = np.hypot(*(xy[indices[1:]] - xy[indices[:-1]]).T) <= self.cfg['speckle_gap_m']
        breaks = np.flatnonzero((np.diff(indices) != 1) | ~next_to) + 1
        groups = np.split(indices, breaks)
        # Hai tia đầu/cuối là hàng xóm khi sensor quét đủ vòng.
        if (full_circle and len(groups) > 1 and indices[0] == 0 and indices[-1] == len(valid) - 1
                and hypot(*(xy[0] - xy[-1])) <= self.cfg['speckle_gap_m']):
            groups[0] = np.concatenate((groups[0], groups.pop()))
        keep = np.zeros(len(valid), dtype=bool)
        for group in groups:
            if len(group) >= self.cfg['speckle_min_points']:
                keep[group] = True
        return keep

    def process_scan(self, msg, transform):
        c = self.cfg
        ranges = np.asarray(msg.ranges)
        low, high = max(c['min_range_m'], msg.range_min), min(c['max_range_m'], msg.range_max)
        if (not isfinite(low + high) or low >= high or not isfinite(msg.angle_increment)
                or not isfinite(msg.angle_min) or not ranges.size):
            self.stats['malformed'] += 1
            return
        # Dùng mask để giữ nguyên thứ tự tia, stamp và thông tin góc của scan.
        finite = np.isfinite(ranges)
        in_range = finite & (ranges >= low) & (ranges < high)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        distances = np.where(in_range, ranges, 0.0)
        xy = np.column_stack((distances * np.cos(angles), distances * np.sin(angles)))
        full_circle = abs(msg.angle_increment) * (len(ranges) + 1) >= 2 * pi
        geometry = self.keep_speckles(xy, in_range, full_circle)
        keep = geometry.copy()
        if transform is not None:
            t, q = transform.transform.translation, transform.transform.rotation
            rotation = np.array([[1 - 2*(q.y*q.y + q.z*q.z), 2*(q.x*q.y - q.z*q.w)],
                                 [2*(q.x*q.y + q.z*q.w), 1 - 2*(q.x*q.x + q.z*q.z)]])
            cells = [tuple(cell) for cell in np.floor(
                (xy[geometry] @ rotation.T + (t.x, t.y)) / c['temporal_cell_m']).astype(int)]
            # Một cell chỉ bỏ một phiếu/lượt. Cho sai số một ô khi điểm nằm sát mép bin.
            supported = [1 + sum(any((x+dx, y+dy) in old for dx in (-1, 0, 1)
                                     for dy in (-1, 0, 1)) for old in self.window)
                         >= c['temporal_n'] for x, y in cells]
            keep[geometry] = supported
            self.window.append(set(cells))
        else:
            # Chờ TF và bỏ scan hết hạn để tránh SLAM nhận dữ liệu sai vị trí.
            self.stats['no_tf'] += 1
            keep[:] = False

        rejected = deepcopy(msg)
        rejected.ranges = np.where(finite & ~keep, ranges, np.nan).tolist()
        self.rejected.publish(rejected)
        if transform is not None and keep.any():
            filtered = deepcopy(msg)
            filtered.ranges = np.where(keep, ranges, np.nan).tolist()
            self.filtered.publish(filtered)
        self.stats.update(scans=1, kept=int(keep.sum()), rejected=int((finite & ~keep).sum()),
                          range=int((finite & ~in_range).sum()), speckle=int((in_range & ~geometry).sum()),
                          temporal=int((geometry & ~keep).sum()) if transform is not None else 0)

    def log_counts(self):
        s = self.stats
        self.get_logger().info(
            f"scan={s['scans']} | giữ={s['kept']} loại={s['rejected']} "
            f"(range={s['range']} speckle={s['speckle']} temporal={s['temporal']}) "
            f"| thiếu TF={s['no_tf']} tràn hàng đợi={s['queue']} scan lỗi={s['malformed']} "
            f"| frame={self.frame or '-'}")
        s.clear()


def main():
    rclpy.init()
    node = ScanFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
