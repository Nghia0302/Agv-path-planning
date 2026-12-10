"""Kiểm tra telemetry, nhịp điều khiển, footprint và LiDAR."""

import math
from time import monotonic

from rclpy.time import Time
from tf2_ros import TransformException

from .localization import PoseDataDelayed
from .planner.clearance import body_limits, turn_samples, wrap
from .settings import (
    SAMPLE_STALE_S,
    TURN_MAX_SAMPLE_AGE_S,
    TURN_SAFETY_LOOKAHEAD_S,
)


class ObstacleStop(ValueError):
    def __init__(self, message, source, contact, *, kind=None, laser_range=None,
                 rotation_offset=0.0, rotation_padding=0.0):
        super().__init__(message)
        self.source, self.contact = source, contact
        self.kind, self.laser_range = kind, laser_range
        self.rotation_offset, self.rotation_padding = rotation_offset, rotation_padding
        self.forward_distance = self.brake_estimate = self.forward_probe = self.rotation_lookahead = 0.0


class SafetyChecks:
    def set_sample(self, key, value, *, mqtt_received_at=None):
        now = monotonic()
        if key == 'imu':
            self.imu_mqtt_received_at = mqtt_received_at  # Chỉ ghi CSV; timestamps điều khiển giữ theo Qt.
            self.imu_rate = 0.0
            previous = self.samples.get('imu')
            if previous is not None and isinstance(value, (int, float)):
                angle, timestamp = previous
                dt = now - timestamp
                if isinstance(angle, (int, float)) and 0.05 <= dt <= TURN_MAX_SAMPLE_AGE_S:
                    self.imu_rate = wrap(math.radians(value - angle)) / dt
        self.samples[key] = (value, now)

    def check_telemetry(self):
        if self.pose is None:
            raise ValueError('Mất định vị. Đã dừng AUTO.')
        for key, label in (('encoder', 'encoder'), ('imu', 'MPU'), ('pwm', 'PWM từ STM32')):
            if key not in self.samples or monotonic() - self.samples[key][1] > SAMPLE_STALE_S:
                raise ValueError(f'Chưa có dữ liệu {label} mới.')
        if not isinstance(self.samples['imu'][0], (int, float)):
            raise ValueError('MPU chưa hiệu chuẩn xong.')

    def inputs(self, *, verify_localization=False):
        self.check_telemetry()
        turning = self.token is not None and (
            self.phase in ('turn', 'turn_trim')
            or self.phase == 'braking' and self.after_brake == 'straight')
        forward = self.token is not None and (
            self.phase == 'straight'
            or self.phase == 'braking' and self.after_brake in ('next', 'recenter'))
        position, heading = self.pose[:2], self.pose[2]
        angular_distance = self.turn_lookahead(heading) if turning else 0.0
        speed = max(0.0, self.pose_velocity[0] * math.cos(heading)
                    + self.pose_velocity[1] * math.sin(heading))
        forward_distance = distance_to_brake = probe = 0.0
        if forward:
            distance_to_brake = speed * (self.pose_age + 0.22)
            if distance_to_brake > 0.40:
                raise ValueError('Odometry quá trễ hoặc tốc độ quá cao để tránh vật cản. Đã dừng AUTO.')
            if self.phase == 'straight':
                a = self.route[self.segment - 1]
                along = sum((value - start) * component for value, start, component
                            in zip(position, a, self.axis))
                probe = min(0.06, max(0.0, self.length - along))
            forward_distance = max(probe, distance_to_brake)
        try:
            offset = margin = 0.0
            if turning:
                hit = self.grid.rotation_collision(position, heading, angular_distance)
                collision = None
                if hit is not None:
                    collision, offset, margin = hit
            else:
                collision = self.grid.footprint_collision(position, heading, forward_distance)
            if collision is not None:
                cell, reason = collision
                message = 'Map: footprint vượt ra ngoài bản đồ. Đã dừng AUTO.'
                if cell is not None:
                    x, y = cell
                    message = f'Map chạm ô ({x:+.3f}, {y:+.3f}) m · {reason}. Đã dừng AUTO.'
                raise ObstacleStop(message, 'map', cell, kind=reason,
                                   rotation_offset=offset, rotation_padding=margin)
            self.scan_clear(angular_distance, forward_distance, verify_localization=verify_localization)
        except ObstacleStop as exc:
            exc.forward_distance = forward_distance
            exc.brake_estimate = distance_to_brake
            exc.forward_probe = probe
            exc.rotation_lookahead = angular_distance
            raise

    def turn_lookahead(self, heading):
        lag = self.pose_age + TURN_SAFETY_LOOKAHEAD_S
        if self.phase == 'braking':
            return max(-math.radians(35), min(math.radians(35), self.imu_rate * lag))
        sign = 1 if self.turn_direction == 5 else -1
        coast = min(math.radians(35), max(0.0, sign * self.imu_rate) * lag)
        remaining = max(0.0, sign * wrap(self.target_heading - heading))
        return sign * max(coast, min(math.radians(12), remaining + self.alignment_tolerance))

    def scan_in_base(self):
        """Trả (x, y, dùng để khớp map, khoảng cách đo từ LiDAR) cho mỗi điểm."""
        latest = self.scan
        if latest is None:
            raise PoseDataDelayed('Chưa nhận LiDAR /scan_live.')
        scan, received = latest
        stamp = Time.from_msg(scan.header.stamp)
        age = abs((self.get_clock().now() - stamp).nanoseconds) / 1e9
        if not scan.ranges or monotonic() - received > SAMPLE_STALE_S or age > SAMPLE_STALE_S:
            raise PoseDataDelayed('LiDAR /scan_live bị gián đoạn hoặc sai đồng hồ.')
        try:
            transform = self.tf.lookup_transform('base_link', scan.header.frame_id, Time())
        except TransformException as exc:
            raise ValueError('Thiếu TF base_link → LiDAR.') from exc
        translate, rotation = transform.transform.translation, transform.transform.rotation
        # Project the scan plane to the base plane, including rotated installations.
        u = 1 - 2 * (rotation.y ** 2 + rotation.z ** 2)
        v = 2 * (rotation.x * rotation.y - rotation.w * rotation.z)
        w = 2 * (rotation.x * rotation.y + rotation.w * rotation.z)
        z = 1 - 2 * (rotation.x ** 2 + rotation.z ** 2)
        points = []
        for index, distance in enumerate(scan.ranges):
            if not scan.range_min <= distance <= scan.range_max or not math.isfinite(distance):
                continue
            phi = scan.angle_min + index * scan.angle_increment
            local_x, local_y = distance * math.cos(phi), distance * math.sin(phi)
            x = translate.x + u * local_x + v * local_y  # Chiếu điểm đo từ frame laser về frame thân xe.
            y = translate.y + w * local_x + z * local_y
            points.append((x, y, index % 3 == 0 and distance < min(scan.range_max, 4.0), distance))
        if not points:
            raise ValueError('LiDAR chưa có điểm đo hợp lệ.')
        return points

    def scan_clear(self, angular_distance=0.0, forward_distance=0.0, *, verify_localization=False):
        angles, margin = turn_samples(angular_distance) if angular_distance else ((0.0,), 0.0)
        axes = [(a, math.cos(a), math.sin(a)) for a in angles]
        front, rear, left, right = body_limits(margin)
        points = self.scan_in_base()
        for x, y, _, distance in points:
            for offset, cosine, sine in axes:
                u, v = x*cosine + y*sine, -x*sine + y*cosine
                if -rear <= u <= front + forward_distance and -right <= v <= left:
                    raise ObstacleStop(
                        f'LiDAR có điểm cản cách đầu quét {distance * 100:.1f} cm. Đã dừng AUTO.',
                        'lidar', (x, y), laser_range=distance,
                        rotation_offset=offset, rotation_padding=margin)
        if verify_localization:
            residual = self.grid.scan_residual([(x, y) for x, y, use, _ in points if use], self.pose)
            if residual is not None and residual > self.grid.config['MAX_SCAN_MAP_RESIDUAL_M']:
                raise ValueError(f'Scan lệch map trung bình {residual:.2f} m tại vị trí TF. Kiểm tra định vị trước khi chạy.')

    def check_control_gap(self, elapsed):
        if elapsed >= self.max_auto_tick_gap:
            raise ValueError(f'Vòng điều khiển Qt trễ {elapsed:.2f} s. Đã yêu cầu dừng AUTO.')
