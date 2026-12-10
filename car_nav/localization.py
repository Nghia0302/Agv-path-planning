"""Nhận pose và scan, kiểm tra TF và gửi vị trí ban đầu."""

import math
from time import monotonic

from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.time import Time
from tf2_ros import TransformException

from .planner.clearance import wrap
from .settings import (
    POSE_STALE_S,
    PREVIEW_TF_WAIT_S,
)


class PoseDataDelayed(ValueError):
    """Một luồng định vị thiếu mẫu mới. Pose cũ mất hiệu lực ngay."""


def yaw(rotation):
    return math.atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                      1 - 2 * (rotation.y ** 2 + rotation.z ** 2))


class Localization:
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

    def on_scan(self, message):
        self.scan = (message, monotonic())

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
