"""Các pha căn hướng, chạy thẳng, phanh và kết thúc đoạn."""

import math
from time import monotonic

from .csv_log import STOP_COLUMNS
from .planner.clearance import wrap
from .settings import (
    ARRIVAL_M,
    BRAKE_LEAD_M,
    CONTINUOUS_COAST,
    CONTINUOUS_HANDOFF,
    CONTINUOUS_START,
    FORWARD_APPROACH_PWM,
    FORWARD_COAST_S,
    FORWARD_PWM,
    HEADING_CONFIG,
    HEADING_CORRECTION,
    HEADING_LIMIT,
    MAX_CROSS_TRACK_M,
    MAX_HEADING_CORRECTIONS,
    MIN_PROGRESS_BETWEEN_CORRECTIONS_M,
    NARROW_MARGIN_M,
    NARROW_PWM,
    NARROW_TURN_TOL,
    PIVOT_PWM,
    PIVOT_TRIM_PWM,
    TURN_MAP_TOL,
    TURN_MAX_SAMPLE_AGE_S,
    TURN_MAX_TRIMS,
    TURN_TOL,
)


class Tracker:
    def drive(self, direction, pwm):
        now = monotonic()
        if direction and self.last_tick_at is not None:
            self.check_control_gap(now - self.last_tick_at)
        if now - self.last_send >= 0.09:  # Giới hạn tần suất gửi lệnh AUTO.
            if not self.transmit(f'DRIVE,{direction},{pwm}'):
                raise ValueError('Mất đường gửi lệnh AUTO qua MQTT.')
            if direction:
                self.last_motion = (direction, pwm)
            self.last_send = monotonic()

    def brake(self, next_step):
        self.phase, self.phase_since = 'braking', monotonic()
        self.after_brake = next_step  # Ghi nhớ pha tiếp theo sau khi xe đứng yên.
        self.still_since = self.phase_since
        self.brake_ticks = self.samples['encoder'][0]
        self.last_send = -math.inf
        self.drive(0, 1)

    def begin_segment(self):
        while self.segment < len(self.route):
            a, b = self.route[self.segment - 1:self.segment + 1]
            length = math.dist(a, b)
            if length >= BRAKE_LEAD_M:
                self.length = length
                self.axis = ((b[0] - a[0]) / length, (b[1] - a[1]) / length)
                self.target_heading = math.atan2(self.axis[1], self.axis[0])
                self.narrow = not self.grid.body_segment_clear(a, b, NARROW_MARGIN_M)
                self.segment_started = None
                self.heading_corrections = 0
                self.last_correction_along = -math.inf
                self.report(f'Đoạn {self.segment}/{len(self.route) - 1} · Căn hướng.')
                self.start_alignment(monotonic())
                return
            self.segment += 1
        error = math.dist(self.pose[:2], self.route[-1])
        if error > ARRIVAL_M:
            self.abort(f'Dừng ngoài dung sai đích · Còn cách {error:.3f} m.')
        else:
            self.abort(f'Đã đến đích theo TF · Lệch đích {error:.3f} m · Lệch ngang lớn nhất {self.max_cross_track:.3f} m.')

    def start_alignment(self, now):
        self.alignment_tolerance = NARROW_TURN_TOL if self.narrow else TURN_TOL
        # Lấy góc map khi đứng yên làm gốc thay đổi góc MPU cho lần căn này.
        self.turn_offset = wrap(self.pose[2] - math.radians(self.samples['imu'][0]))
        self.turn_attempts = 0
        self.trim_no_gain = 0
        self.trim_error = self.trim_deadline = None
        error = self.turn_error()
        if abs(error) <= CONTINUOUS_START:
            self.align_or_drive(now, error)
        else:
            self.phase, self.phase_since = 'turn', now
            self.turn_direction = 5 if error > 0 else 6

    def recenter_segment(self, now):
        current = self.pose[:2]
        waypoint = self.route[self.segment]
        if math.dist(current, waypoint) <= ARRIVAL_M:
            self.segment += 1
            self.begin_segment()
            return
        # Kiểm tra đoạn nối từ pose thực sau khi phanh, cả góc xoay và các điểm sau đó.
        remaining = [current, *self.route[self.segment:]]
        if not (self.grid.path_clear(remaining, self.pose[2]) and self.grid.has_route_clearance(remaining)):
            raise ValueError('Đường quay lại tuyến chưa đủ khoảng hở. Đã dừng AUTO.')
        self.target_heading = math.atan2(waypoint[1] - current[1], waypoint[0] - current[0])
        self.narrow = self.narrow or not self.grid.body_segment_clear(current, waypoint, NARROW_MARGIN_M)
        self.start_alignment(now)

    def wait_still(self, now):
        self.drive(0, 1)
        ticks, encoder_stamp = self.samples['encoder']
        pwm, pwm_stamp = self.samples['pwm']
        turn_samples_old = (self.after_brake == 'straight'
                            and min(encoder_stamp, self.samples['imu'][1]) < self.phase_since)
        if turn_samples_old or any(pwm[:2]) or pwm_stamp < self.phase_since or max(
                abs(a - b) for a, b in zip(ticks, self.brake_ticks)) > 3:
            self.still_since, self.brake_ticks = now, ticks
        if now - self.phase_since > 2.5:
            raise ValueError('Xe chưa dừng hẳn sau lệnh dừng.')
        return now - self.still_since >= 0.35

    def finish_brake(self, now, imu_error, trim_gain_deg):
        if self.after_brake == 'straight':
            self.align_or_drive(now, imu_error, trim_gain_deg)
        elif self.after_brake == 'segment':
            self.begin_segment()
        elif self.after_brake == 'recenter':
            self.recenter_segment(now)
        else:
            error = math.dist(self.pose[:2], self.route[self.segment])
            if error > ARRIVAL_M:
                raise ValueError(f'Lệch điểm cuối đoạn {self.segment} {error:.3f} m.')
            self.segment += 1
            self.begin_segment()

    def turn_error(self):
        imu, received = self.samples['imu']
        if monotonic() - received > TURN_MAX_SAMPLE_AGE_S:
            raise ValueError('Mẫu MPU đến trễ trong lúc căn hướng.')
        return wrap(self.target_heading - self.turn_offset - math.radians(imu))

    def align_or_drive(self, now, imu_error, trim_gain_deg=None):
        # Sau khi dừng, dùng góc map mới để quyết định căn tiếp hay chạy thẳng.
        error = wrap(self.target_heading - self.pose[2])
        if abs(wrap(error - imu_error)) > TURN_MAP_TOL:
            raise ValueError(f'Góc sau khi dừng lệch {math.degrees(error):+.1f}° trên map, '
                             f'{math.degrees(imu_error):+.1f}° theo MPU. Hãy kiểm tra định vị.')
        if trim_gain_deg is not None:
            minimum = HEADING_CONFIG['TRIM_MIN_GAIN_DEG']
            self.trim_no_gain = self.trim_no_gain + 1 if trim_gain_deg < minimum else 0
            if self.trim_no_gain >= HEADING_CONFIG['TRIM_NO_GAIN_LIMIT']:
                raise ValueError(f'{self.trim_no_gain} xung liên tiếp cải thiện dưới {minimum:g}° '
                                 f'theo MPU. Còn lệch {math.degrees(error):+.1f}° trên map. Đã dừng AUTO.')

        remaining = abs(error)
        if remaining <= self.alignment_tolerance:
            self.phase, self.phase_since = 'straight', now
            if self.segment_started is None:
                self.segment_started = now
            self.report(f'Đoạn {self.segment}/{len(self.route) - 1} · Chạy thẳng.')
            return

        if self.turn_attempts >= TURN_MAX_TRIMS:
            raise ValueError(f'Căn hướng đã hết {self.turn_attempts}/{TURN_MAX_TRIMS} nhịp bù. '
                             f'Còn lệch {math.degrees(error):+.1f}° trên map, '
                             f'dung sai ±{math.degrees(self.alignment_tolerance):g}°. Đã dừng AUTO.')
        if remaining > CONTINUOUS_START:
            raise ValueError(f'Sau khi phanh, góc trên map còn lệch {math.degrees(error):+.1f}°, '
                             f'vượt giới hạn bù {math.degrees(CONTINUOUS_START):g}°. Đã dừng AUTO.')
        if self.trim_error is not None:
            improvement = abs(self.trim_error) - remaining
            if improvement < -math.radians(2) or (self.trim_error * error < 0 and improvement < math.radians(1)):
                raise ValueError(f'Sai số căn hướng còn {math.degrees(error):+.1f}° sau khi bù. Đã dừng AUTO.')

        # Đồng bộ gốc MPU tại vị trí đứng yên cho nhịp quay kế tiếp.
        self.turn_offset = wrap(self.pose[2] - math.radians(self.samples['imu'][0]))
        self.turn_attempts += 1
        self.trim_error = error
        self.trim_pulse_ms = min(HEADING_CONFIG['TRIM_MAX_MS'], max(
            HEADING_CONFIG['TRIM_MIN_MS'], math.degrees(remaining) / HEADING_CONFIG['GAIN_DEG_PER_MS']))
        self.turn_direction = 5 if error > 0 else 6
        self.trim_deadline = None
        self.phase, self.phase_since = 'turn_trim', now
        self.last_send = -math.inf

    def track_turn(self, now, error):
        if self.phase == 'turn_trim':
            if self.trim_deadline is not None and now >= self.trim_deadline:
                self.brake('straight')
            else:
                self.drive(self.turn_direction, PIVOT_TRIM_PWM)
                if self.trim_deadline is None:
                    self.trim_deadline = self.last_send + self.trim_pulse_ms / 1000.0
            return

        direction_sign = 1 if self.turn_direction == 5 else -1
        imu_age = max(0.0, now - self.samples['imu'][1])
        signed_rate = direction_sign * self.imu_rate
        elapsed = now - self.phase_since
        if elapsed > 0.4 and signed_rate < -math.radians(12):
            raise ValueError('Xe quay ngược với chiều lệnh. Đã dừng AUTO.')
        closing_rate = max(0.0, signed_rate)
        # Bù góc trượt đã đo. Tốc độ MPU chỉ bù phần góc đã đi trong lúc chờ mẫu.
        travel_before_stop = min(CONTINUOUS_START, CONTINUOUS_COAST + closing_rate * imu_age)
        remaining = direction_sign * error - travel_before_stop
        if (abs(error) <= self.alignment_tolerance or remaining <= CONTINUOUS_HANDOFF
                or (direction_sign * error <= CONTINUOUS_START
                    and closing_rate < math.radians(8) and elapsed > 0.6)):
            self.brake('straight')
        elif elapsed > 12:
            raise ValueError('Quay quá thời gian cho phép.')
        else:
            # Chỉ pha này quay liên tục. Các xung bù chạy sau khi phanh.
            self.drive(self.turn_direction, PIVOT_PWM)

    def track(self, now):
        if self.phase == 'arming':  # Chờ bridge xác nhận trước khi điều khiển.
            if now - self.phase_since > 2.0:
                raise ValueError('Pi chưa xác nhận AUTO. Kiểm tra bridge trên Pi đã bật quyền chạy AUTO.')
            return
        x, y, theta = self.pose
        if (math.dist(self.pose[:2], self.previous_pose[:2]) > 0.23
                or abs(wrap(theta - self.previous_pose[2])) > math.radians(30)):
            raise ValueError('Vị trí hoặc góc TF thay đổi đột ngột.')
        self.previous_pose = self.pose

        cross = None
        if self.phase == 'straight':
            base_x, base_y = self.route[self.segment - 1]
            dx, dy = x - base_x, y - base_y
            ux, uy = self.axis
            along = dx * ux + dy * uy  # Tiến độ dọc đoạn tính bằng mét.
            cross = dx * uy - dy * ux
            self.max_cross_track = max(self.max_cross_track, abs(cross))
        turning = self.phase in ('turn', 'turn_trim')
        braking = self.phase == 'braking'
        stopped = braking and self.wait_still(now)
        finishing_turn = braking and self.after_brake == 'straight'
        turn_error = self.turn_error() if turning or (stopped and finishing_turn) else None
        trimming = (self.phase == 'turn_trim'
                    or (finishing_turn and self.trim_deadline is not None))
        trim_gain_deg = None
        if trimming and stopped:
            trim_gain_deg = round(math.degrees(abs(self.trim_error) - abs(turn_error)), 2)
        self.writer.writerow((*self.telemetry_row(now, cross, turn_error, trimming, trim_gain_deg),
                              *(None,) * len(STOP_COLUMNS), self.replan_count, '', ''))
        if braking:
            if stopped:
                self.finish_brake(now, turn_error, trim_gain_deg)
            return
        if turning:
            self.track_turn(now, turn_error)
            return

        error = wrap(self.target_heading - theta)
        elapsed = now - self.segment_started
        if abs(cross) > MAX_CROSS_TRACK_M or abs(error) > HEADING_LIMIT:
            raise ValueError(f'Lệch tuyến ở đoạn {self.segment} · Ngang {abs(cross):.3f} m, góc {math.degrees(error):+.1f}°.')
        remaining = self.length - along
        vx, vy = self.pose_velocity
        speed = max(0.0, vx * ux + vy * uy)
        braking_distance = max(BRAKE_LEAD_M, min(0.12, speed * (self.pose_age + FORWARD_COAST_S)))
        if remaining <= braking_distance:
            self.brake('next')
        elif elapsed > max(8.0, self.length / 0.08 + 4.0):
            raise ValueError('Đi thẳng quá thời gian cho phép.')
        elif abs(error) >= HEADING_CORRECTION:
            if (self.heading_corrections >= MAX_HEADING_CORRECTIONS
                    or along - self.last_correction_along < MIN_PROGRESS_BETWEEN_CORRECTIONS_M):
                raise ValueError('Xe lại lệch hướng sau khi căn. Đã dừng AUTO.')
            self.heading_corrections += 1
            self.last_correction_along = along
            self.brake('recenter')
            self.report(f'Đoạn {self.segment} · Lệch góc {math.degrees(error):+.1f}°. Đang phanh để căn lại.')
        else:
            pwm = FORWARD_APPROACH_PWM if remaining < 0.20 else FORWARD_PWM
            self.drive(1, min(pwm, NARROW_PWM) if self.narrow else pwm)
