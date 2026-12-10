"""Dừng và tìm lại tuyến sau khi phát hiện vật cản."""

from concurrent.futures import CancelledError
from dataclasses import dataclass
import math
from time import monotonic

from rclpy.time import Time
from tf2_ros import TransformException

from .route_preview import PendingPlan
from .safety import ObstacleStop
from .settings import (
    MAX_REPLANS,
    POSE_STALE_S,
    REPLAN_COOLDOWN_S,
    REPLAN_MIN_PROGRESS_M,
    REPLAN_WAIT_S,
)


@dataclass
class Recovery:
    goal: tuple
    stop: ObstacleStop
    stationary_at: float | None = None
    stationary_ticks: tuple | None = None
    request: PendingPlan | None = None


class RouteRecovery:
    def start_recovery(self, stop):
        if self.phase == 'arming' or self.recovery is not None or len(self.route) < 2:
            self.abort(stop)
            return
        if self.replan_count >= MAX_REPLANS:
            self.abort(stop, detail=f' Đã hết {MAX_REPLANS} lượt replan cho đích này.')
            self.publish_route([])
            return
        snapshot = self.telemetry_row(monotonic())
        self.brake('replan')  # Dùng STOP hiện có và giữ phiên bằng lệnh 0 trong lúc chờ.
        self.recovery = Recovery(self.route[-1], stop)
        detail = self.write_obstacle_stop(stop, snapshot=snapshot)
        cause = str(stop).replace(' Đã dừng AUTO.', '')
        self.report(f'{cause} Đang phanh trước khi replan.{detail}')

    def recovery_position(self):
        # Xác nhận có dịch chuyển cả trên map lẫn odom, tránh đếm nhảy pose là tiến độ.
        try:
            transform = self.tf.lookup_transform('odom', 'base_link', Time())
        except TransformException as exc:
            raise ValueError('Thiếu odom khi replan. Đã dừng AUTO.') from exc
        stamp = Time.from_msg(transform.header.stamp).nanoseconds
        now = self.get_clock().now().nanoseconds
        if stamp <= 0 or abs(now-stamp)/1e9 > POSE_STALE_S:
            raise ValueError('Odom quá cũ khi replan. Đã dừng AUTO.')
        p = transform.transform.translation
        if not all(map(math.isfinite, (p.x, p.y))):
            raise ValueError('Odom không hợp lệ khi replan. Đã dừng AUTO.')
        return self.pose[:2], (p.x, p.y)

    def recover(self, now):
        recovery = self.recovery
        self.check_telemetry()
        self.scan_in_base()  # Mất scan trong lúc chờ cũng hủy phiên.
        ticks, encoder_stamp = self.samples['encoder']
        if recovery.stationary_at is None:
            if not self.wait_still(now) or encoder_stamp <= self.phase_since:
                return
            recovery.stationary_at = now
            recovery.stationary_ticks = ticks
            self.write_replan_event('stationary', 'PWM đã về 0, encoder xác nhận xe đứng yên.')
        else:
            self.drive(0, 1)
            if any(self.samples['pwm'][0][:2]) or max(
                    abs(a-b) for a, b in zip(ticks, recovery.stationary_ticks)) > 3:
                raise ValueError('Xe dịch chuyển khi đang chờ replan. Đã dừng AUTO.')

        if now - recovery.stationary_at < REPLAN_COOLDOWN_S:
            return
        if (recovery.stop.source == 'lidar' and recovery.request is None
                and now-recovery.stationary_at >= REPLAN_WAIT_S):
            raise ValueError('Hết thời gian chờ LiDAR xác nhận đường trống. Đã dừng AUTO.')
        if self.scan[1] <= recovery.stationary_at:
            return
        if recovery.stop.source == 'lidar':
            try:
                self.scan_clear(recovery.stop.rotation_lookahead, recovery.stop.forward_distance)
            except ObstacleStop as exc:
                if recovery.request is not None:
                    raise ValueError('Vật cản LiDAR còn trong vùng dự báo. Đã dừng AUTO.') from exc
                return

        request = recovery.request
        if request is None:
            position = self.recovery_position()
            if (self.last_replan_position is not None
                    and min(math.dist(a,b) for a,b in zip(position,self.last_replan_position)) < REPLAN_MIN_PROGRESS_M):
                raise ValueError(f'Xe chưa tiến thêm {REPLAN_MIN_PROGRESS_M:.2f} m từ lần replan trước. Đã dừng AUTO.')
            recovery.request = self.submit_plan(recovery.goal)
            self.replan_count += 1
            label = f'Replan lần {self.replan_count}/{MAX_REPLANS}'
            self.write_replan_event('planning', label)
            self.report(f'{label} · Xe đứng yên, đang tính tuyến…')
            return
        if not request.future.done():
            return
        if request.grid is not self.grid:
            raise ValueError('Map đã đổi trong lúc replan. Đã dừng AUTO.')
        try:
            plan = request.future.result()
        except CancelledError as exc:
            raise ValueError('Đã hủy replan. Xe dừng.') from exc
        except Exception as exc:
            raise ValueError(f'Replan lần {self.replan_count}/{MAX_REPLANS} thất bại · {exc}') from exc
        route = self.validate_preview(plan.points)
        self.inputs(verify_localization=True)  # Kiểm tra lại dữ liệu mới và thân xe trước khi kết thúc chế độ chờ.
        if len(route) == 1:
            self.abort('Xe đã ở gần đích sau khi phanh.')
            return
        self.last_replan_position = self.recovery_position()
        self.segment = 1
        self.previous_pose = self.pose
        self.publish_route(route)
        gaps = (self.grid.segment_clearance(*route[:2]), *plan.clearances[1:])
        self.report(f'Replan lần {self.replan_count}/{MAX_REPLANS} · Tuyến mới đủ hở.')
        self.begin_segment()
        if self.token is not None:
            self.write_replan_event('resume', f'Hở tối thiểu {min(gaps)*100:.1f} cm.')
            self.recovery = None  # Lượt điều khiển sau vẫn phải qua inputs() trước khi phát chuyển động.
