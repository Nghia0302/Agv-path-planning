"""Ghép các phần của AUTO với ROS 2 và giao diện Qt."""

from concurrent.futures import ThreadPoolExecutor
import csv
import json
import math
from secrets import token_hex
from threading import Thread
from time import monotonic

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path as RosPath
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from .csv_log import CsvLog, REPLAN_COLUMNS, STOP_COLUMNS, TELEMETRY_COLUMNS
from .localization import Localization
from .recovery import RouteRecovery
from .route_preview import RoutePreview
from .safety import ObstacleStop, SafetyChecks
from .settings import (
    POSE_POLL_S,
    WORKSPACE,
)

from .tracker import Tracker


MAP_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class AutoNavigation(Localization, RoutePreview, SafetyChecks, Tracker, RouteRecovery, CsvLog, Node):
    def __init__(self, send, report, draw_map, draw_pose, draw_route, draw_plan_error=None):
        # Dock dùng tọa độ hệ map. Chỉ bật gửi tự động khi xe thực sự khởi động ở dock.
        try:
            config = json.loads((WORKSPACE / 'config/navigation' / 'localization_config.json').read_text(encoding='utf-8'))
            self.dock = tuple(float(config['dock'][key]) for key in ('x_m', 'y_m', 'yaw_deg'))
            self.initial_xy_sigma = float(config['initialpose_sigma_xy_m'])
            self.initial_yaw_sigma = math.radians(float(config['initialpose_sigma_yaw_deg']))
            self.dock_pending = config['auto_initialpose_on_start']
            self.max_auto_tick_gap = float(config.get('max_auto_tick_gap_s', 0.50))
            if not 0.0 < self.max_auto_tick_gap <= 0.50:
                raise ValueError('max_auto_tick_gap_s phải lớn hơn 0 và tối đa 0.50 giây.')
            if (not isinstance(self.dock_pending, bool)
                    or not all(map(math.isfinite, (*self.dock, self.initial_xy_sigma, self.initial_yaw_sigma)))
                    or min(self.initial_xy_sigma, self.initial_yaw_sigma) <= 0):
                raise ValueError('Tọa độ dock hoặc độ bất định không hợp lệ.')
        except (OSError, KeyError, TypeError, ValueError) as exc:
            raise RuntimeError(f'Kiểm tra localization_config.json: {exc}') from exc

        context = Context()
        rclpy.init(args=[], context=context, signal_handler_options=SignalHandlerOptions.NO)
        super().__init__('qt_auto_navigation', context=context)
        self.send, self.report = send, report
        self.draw_map, self.draw_pose, self.draw_route = draw_map, draw_pose, draw_route
        self.draw_plan_error = draw_plan_error
        self.plan_executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='route_planner')
        self.pending_plan = None
        self.preview_wait_until = None
        self.ros_executor = SingleThreadedExecutor(context=context)  # Qt gọi tick() để chạy executor từng nhịp.
        self.ros_executor.add_node(self)
        self.tf = Buffer()
        self.create_subscription(OccupancyGrid, '/map', self.on_map, MAP_QOS)
        self.path_pub = self.create_publisher(RosPath, '/car/orthogonal_path', MAP_QOS)
        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)

        self.grid = self.map_key = self.scan = None
        self.pose = None
        self.pose_stamp = None
        self.pose_age = 0.0
        self.pose_velocity = (0.0, 0.0)
        self.samples = {}
        self.imu_mqtt_received_at = None
        self.imu_rate = 0.0
        self.route = []
        self.token = None
        self.recovery = None
        self.replan_count = 0
        self.last_replan_position = None
        self.last_motion = None
        self.log_file = self.writer = None
        self.next_update = 0.0
        self.next_pose_poll = 0.0
        self.last_slam_pose = None
        self.reset_requested_at = None
        self.last_tick_at = None

        # Nhận dữ liệu định vị cả khi Qt đang bận vẽ qua X11. Các callback
        # này chỉ cập nhật TF và mẫu ROS, thao tác GUI vẫn nằm trên luồng Qt.
        self.localization_node = Node('qt_auto_localization_input', context=context)
        self.listener = TransformListener(self.tf, self.localization_node)
        self.localization_node.create_subscription(
            LaserScan, '/scan_live', self.on_scan, qos_profile_sensor_data)
        self.localization_node.create_subscription(
            PoseWithCovarianceStamped, '/pose', self.on_slam_pose, 5)
        self.localization_executor = SingleThreadedExecutor(context=context)
        self.localization_executor.add_node(self.localization_node)
        self.localization_thread = Thread(target=self.localization_executor.spin, name='ros-localization')
        self.localization_thread.start()

    def start(self):
        if self.token is not None:
            return
        if len(self.route) < 2:
            raise ValueError('Hãy xem tuyến trước khi chạy.')
        self.inputs(verify_localization=True)
        route = self.validate_preview(self.route)
        if any(self.samples['pwm'][0][:2]):
            raise ValueError('Đợi PWM hai bánh về 0 trước khi chạy AUTO.')

        self.publish_route(route)
        self.segment = 1
        self.phase = 'arming'
        self.phase_since = self.last_send = monotonic()
        self.previous_pose = self.pose
        filename = WORKSPACE / 'log' / f'auto_orthogonal_{token_hex(6)}.csv'
        filename.parent.mkdir(exist_ok=True)
        self.log_file = filename.open('x', newline='', encoding='utf-8', buffering=1)
        self.writer = csv.writer(self.log_file)
        self.writer.writerow((*TELEMETRY_COLUMNS, *STOP_COLUMNS, *REPLAN_COLUMNS))
        self.run_since = self.phase_since
        self.target_heading = None
        self.max_cross_track = 0.0
        self.replan_count = 0
        self.last_replan_position = None
        self.last_motion = None
        self.token = token_hex(8)
        if not self.transmit('ARM', qos=1):  # Yêu cầu Pi xác nhận phiên đã sẵn sàng.
            self.abort('MQTT không gửi được yêu cầu chạy AUTO.')
            return
        self.report(f'Đang chờ Pi xác nhận AUTO. Log {filename.name}')

    def transmit(self, action, qos=0):
        return self.send(f'TEST,{self.token},{action}', qos)

    def bridge_reply(self, payload):
        if self.token is None:
            return
        prefix = f'TEST,{self.token},'.encode('ascii')
        if not payload.startswith(prefix):
            return
        state = payload[len(prefix):]
        if state == b'ARMED' and self.phase == 'arming':
            self.brake('segment')  # Đợi xe đứng yên trước khi vào đoạn đầu.
        elif state.startswith(b'REJECTED,'):
            reason = self.rejection_message(state.split(b',')[1:])
            if reason is not None:
                self.abort(reason)
        elif state == b'REJECTED':
            if self.phase == 'arming':
                reason = 'Pi từ chối mở phiên AUTO. Kiểm tra cờ --allow-auto và phản hồi PIV? của STM32.'
            elif self.last_motion is not None:
                direction, pwm = self.last_motion
                motion = {1: 'tiến', 5: 'quay trái tại chỗ', 6: 'quay phải tại chỗ'}.get(direction, 'di chuyển')
                reason = f'Phiên AUTO bị từ chối khi {motion} ở PWM {pwm}%. Đã yêu cầu dừng.'
            else:
                reason = 'Pi hoặc STM32 từ chối phiên AUTO sau khi đã xác nhận. Đã yêu cầu dừng.'
            self.abort(reason)
        elif state == b'CANCELLED':
            self.abort('Pi đã dừng phiên AUTO.')

    @staticmethod
    def rejection_message(fields):
        if not fields:
            return None
        setup = {
            b'AUTO_DISABLED': 'Bridge chưa bật --allow-auto.',
            b'AUTO_BUSY': 'Bridge đang xử lý phiên hoặc lệnh khác.',
            b'PIVOT_UNSUPPORTED': 'STM32 chưa trả ACK,PIVOT cho PIV?.',
        }
        if len(fields) == 1 and fields[0] in setup:
            return f'Pi từ chối mở AUTO · {setup[fields[0]]}'
        if len(fields) not in (4, 7) or fields[0] != b'DRIVE':
            return None
        try:
            _, direction, pwm, code, *snapshot = (field.decode('ascii') for field in fields)
            int(direction)
            int(pwm)
            if snapshot:
                left, right, gap = map(int, snapshot)
        except (ValueError, UnicodeError):
            return None
        message = f'STM32 từ chối DRIVE,{direction},{pwm} · {code}.'
        encoder_side = {'ENCODER_LEFT': 'trái', 'ENCODER_RIGHT': 'phải', 'ENCODER_BOTH': 'cả hai'}
        if code in encoder_side and snapshot:
            message += (f' Encoder {encoder_side} không hợp lệ. Tick theo chiều lệnh '
                        f'L={left}, R={right}, cách mẫu hợp lệ {gap} ms.')
        if code == 'LEGACY_ERR':
            message += ' Firmware trả ERR chung.'
        return message

    def abort(self, reason=None, *, detail=''):
        active = self.token is not None
        if active:
            self.transmit('END', qos=1)  # Báo bridge kết thúc phiên trước khi tính và ghi chẩn đoán.
            self.token = None
        recovery, self.recovery = self.recovery, None
        if recovery is not None and recovery.request is not None:
            recovery.request.cancel.set()
            recovery.request.future.cancel()
        message = (str(reason) + detail) if reason else None
        if self.log_file is not None:
            try:
                if active and isinstance(reason, ObstacleStop):
                    message += self.write_obstacle_stop(reason)
                if recovery is not None:
                    self.write_replan_event('stopped', message or 'Kết thúc phiên.')
            except (OSError, csv.Error) as exc:
                message = (message or 'Đã dừng AUTO.') + f' Lỗi ghi CSV chẩn đoán: {exc}'
            finally:
                try:
                    self.log_file.close()
                finally:
                    self.log_file = self.writer = None
        if recovery is not None:
            self.publish_route([])
        if message:
            if active:
                self.get_logger().info(f'AUTO kết thúc · {message}')
            self.report(message)

    def close(self):
        self.abort()
        self.cancel_plan()
        self.plan_executor.shutdown(wait=False, cancel_futures=True)
        self.localization_executor.shutdown()
        self.localization_thread.join()
        self.localization_node.destroy_node()
        self.ros_executor.shutdown()
        self.destroy_node()
        rclpy.try_shutdown(context=self.context)

    def tick(self, *, allow_dock_reset=True):
        started = monotonic()
        previous_tick, self.last_tick_at = self.last_tick_at, started
        try:
            if self.token is not None and previous_tick is not None:
                self.check_control_gap(started - previous_tick)
            for _ in range(8):
                self.ros_executor.spin_once(timeout_sec=0)
            now = monotonic()
            if now >= self.next_pose_poll:
                self.next_pose_poll = now + POSE_POLL_S
                # Gửi dock một lần sau khi DDS đã tìm thấy node định vị.
                if (allow_dock_reset and self.dock_pending and self.grid is not None
                        and self.initial_pose_pub.get_subscription_count()):
                    self.dock_pending = False
                    try:
                        self.reset_location(*self.dock)
                    except ValueError as exc:
                        self.report(str(exc))
                self.poll_pose()
            self.poll_plan()
            if now < self.next_update:
                return
            self.next_update = now + (0.03 if self.token is not None and self.phase == 'turn_trim' else 0.085)
            if self.token is not None:
                if self.recovery is not None:
                    self.recover(now)
                else:
                    self.inputs()
                    self.track(now)  # Chỉ điều khiển khi có phiên và đầu vào hợp lệ.
        except ObstacleStop as exc:
            try:
                self.start_recovery(exc)
            except (ValueError, OSError, csv.Error) as error:
                self.abort(f'Không thể replan. Đã dừng AUTO. {error}')
        except (ValueError, OSError, csv.Error) as exc:
            self.abort(str(exc))
