"""Cột CSV, mẫu telemetry và chẩn đoán khi dừng hoặc replan."""

import math
from time import monotonic

from .planner.clearance import body_limits, footprint_cell_gap, point_body_gap
from .settings import (
    FRONT_M,
    LEFT_M,
    PIVOT_TRIM_PWM,
    REAR_M,
    RIGHT_M,
)


# Giữ các cột telemetry cũ ở nguyên vị trí. Các cột dừng để trống ở mẫu thường.
TELEMETRY_COLUMNS = (
    'elapsed_s', 'segment', 'phase', 'x_m', 'y_m', 'map_yaw_deg',
    'target_heading_deg', 'imu_yaw_deg', 'encoder_left_ticks', 'encoder_right_ticks',
    'pwm_left_pct', 'pwm_right_pct', 'heading_hold', 'cross_track_m', 'turn_error_deg',
    'imu_rate_deg_s', 'trim_pwm_pct', 'trim_pulse_ms', 'trim_improvement_deg', 'imu_telemetry_age_s',
)

STOP_COLUMNS = (
    'stop_source', 'stop_reason', 'stop_cell_x_m', 'stop_cell_y_m', 'stop_cell_kind',
    'stop_lidar_range_m', 'body_gap_m', 'static_footprint_gap_m',
    'forecast_gap_without_turn_padding_m', 'forecast_footprint_gap_m',
    'forward_distance_m', 'brake_estimate_m', 'forward_probe_m', 'pose_age_s',
    'rotation_lookahead_deg', 'rotation_sample_offset_deg', 'rotation_sample_padding_m',
)


REPLAN_COLUMNS = ('replan_attempt', 'replan_event', 'replan_detail')


class CsvLog:
    def write_obstacle_stop(self, stop, *, snapshot=None):
        position, heading = self.pose[:2], self.pose[2]
        sample_heading = heading + stop.rotation_offset
        static_bounds = body_limits()
        front, rear, left, right = static_bounds
        forward_bounds = (front + stop.forward_distance, rear, left, right)
        margin = stop.rotation_padding
        forecast_bounds = tuple(side + margin for side in forward_bounds)
        body = static = without_turn_margin = forecast = None
        cx = cy = None
        if stop.source == 'map' and stop.contact is not None:
            cx, cy = stop.contact
            resolution = self.grid.resolution
            body = footprint_cell_gap(position, heading, (FRONT_M, REAR_M, LEFT_M, RIGHT_M),
                                      stop.contact, resolution)
            static = footprint_cell_gap(position, heading, static_bounds, stop.contact, resolution)
            without_turn_margin = footprint_cell_gap(position, sample_heading, forward_bounds,
                                                     stop.contact, resolution)
            forecast = footprint_cell_gap(position, sample_heading, forecast_bounds, stop.contact, resolution)
        elif stop.source == 'lidar':
            x, y = stop.contact
            c, s = math.cos(stop.rotation_offset), math.sin(stop.rotation_offset)
            sample_point = (x*c + y*s, -x*s + y*c)
            body = point_body_gap((x, y), (FRONT_M, REAR_M, LEFT_M, RIGHT_M))
            static = point_body_gap((x, y), static_bounds)
            without_turn_margin = point_body_gap(sample_point, forward_bounds)
            forecast = point_body_gap(sample_point, forecast_bounds)
        sweep_deg = math.degrees(stop.rotation_lookahead)
        sample_deg = math.degrees(stop.rotation_offset)
        telemetry = snapshot if snapshot is not None else self.telemetry_row(monotonic())
        self.writer.writerow((*telemetry, stop.source, str(stop), cx, cy, stop.kind,
                              stop.laser_range, body, static, without_turn_margin, forecast,
                              stop.forward_distance, stop.brake_estimate, stop.forward_probe,
                              self.pose_age, sweep_deg, sample_deg, margin,
                              self.replan_count, 'obstacle', ''))
        summary = '' if body is None else (
            f' Hở thân {body*100:.1f} cm · có đệm {static*100:.1f} cm · sau dự báo {forecast*100:.1f} cm.')
        return (summary + f' Dò tiến {stop.forward_distance*100:.1f} cm '
                f'(phanh {stop.brake_estimate*100:.1f} cm, dò tối thiểu {stop.forward_probe*100:.1f} cm)'
                f' · xoay dự báo {sweep_deg:+.1f}°, mẫu chặn {sample_deg:+.1f}°, đệm thêm {margin*100:.1f} cm.')

    def write_replan_event(self, event, detail):
        now = monotonic()
        if self.pose is None or any(key not in self.samples for key in ('encoder', 'pwm', 'imu')):
            # Hàng kết thúc vẫn có lý do nếu định vị hoặc telemetry đã mất.
            row = (round(now-self.run_since, 3), self.segment, self.phase, *(None,) * (len(TELEMETRY_COLUMNS)-3))
        else:
            row = self.telemetry_row(now)
        self.writer.writerow((*row, *(None,) * len(STOP_COLUMNS), self.replan_count, event, detail))

    def telemetry_row(self, now, cross=None, turn_error=None, trimming=False, trim_gain_deg=None):
        x, y, heading = self.pose
        pwm_left, pwm_right, heading_hold = self.samples['pwm'][0]
        imu_age = (None if self.imu_mqtt_received_at is None
                   else max(0.0, now - self.imu_mqtt_received_at))
        return (round(now - self.run_since, 3), self.segment, self.phase, x, y, math.degrees(heading),
                math.degrees(self.target_heading) if self.target_heading is not None else '',
                self.samples['imu'][0], *self.samples['encoder'][0],
                pwm_left / 10, pwm_right / 10, int(heading_hold), cross,
                math.degrees(turn_error) if turn_error is not None else None,
                math.degrees(self.imu_rate), PIVOT_TRIM_PWM if trimming else None,
                self.trim_pulse_ms if trimming else None, trim_gain_deg, imu_age)
