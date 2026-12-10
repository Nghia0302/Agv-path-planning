

# 1. PyQt5 dựng giao diện, Paho MQTT gửi lệnh và nhận dữ liệu cảm biến.
import math
import os
import re
import sys
from collections import deque
from datetime import datetime
from ipaddress import ip_address
from time import monotonic

import paho.mqtt.client as mqtt  # Paho quản lý kết nối broker. Qt nhận dữ liệu qua signal để cập nhật cửa sổ.

from PyQt5.QtCore import QEvent, QPointF, QRectF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QCursor, QFont, QPainter, QPainterPath, QPen, QPolygonF
from PyQt5.QtWidgets import (
    QApplication, QButtonGroup, QCheckBox, QDialog, QDialogButtonBox, QFormLayout,
    QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QMessageBox,
    QPlainTextEdit, QProgressBar, QPushButton,
    QRadioButton, QSpinBox, QVBoxLayout, QWidget,
)

from map_renderer import COLORS as MAP_COLORS, CONFIG as MAP_DISPLAY, render_map

# 2. Màu và kiểu hiển thị.
CYAN = '#22d3ee'
DEFAULT_BROKER_IP = '192.168.1.17'  # Giá trị điền sẵn trong hộp kết nối. Người dùng có thể đổi sang IP Pi đang dùng.
DRIVE_TOPIC = 'car/manual/test'  # Kênh lệnh chung cho lái tay và phiên AUTO. Bridge trên Pi nghe topic này.
ENCODER_TOPIC = 'car/telemetry/encoder'
IMU_TOPIC = 'car/telemetry/imu'
DRIVE_STATE_TOPIC = 'car/telemetry/drive'
BATTERY_TOPIC = 'car/telemetry/battery'
BATTERY_REPLY = re.compile(rb'(?:100|[0-9]{1,2})')  # Mẫu regex chỉ chấp nhận phần trăm pin từ 0 đến 100.
IMU_REPLY = re.compile(rb'IMU,(OFF|CAL|-?[0-9]{1,5})\n')  # IMU báo OFF/CAL, hoặc yaw theo phần trăm độ dưới dạng số nguyên.
DRIVE_STATE_REPLY = re.compile(rb'PWM,([0-9]{1,4}),([0-9]{1,4}),([01])\n')  # Ba nhóm là PWM trái, PWM phải và cờ giữ hướng 0/1.
IMU_STATE_TEXT = {b'OFF': 'Chưa kết nối MPU6050', b'CAL': 'Đang hiệu chuẩn…'}
DRIVE_REFRESH_MS = 150
DRIVE_LABELS = {1: 'Tiến', 2: 'Lùi', 3: 'Rẽ trái', 4: 'Rẽ phải'}
DRIVE_KEYS = {Qt.Key_W: 1, Qt.Key_S: 2, Qt.Key_A: 3, Qt.Key_D: 4}  # Ánh xạ phím W/S/A/D sang mã tiến/lùi/trái/phải gửi xuống bridge.
SENSOR_STALE_MS = 1000  # Quá thời gian này mà không có mẫu mới thì xóa trạng thái hiển thị của cảm biến.
ENCODER_ZERO_STILL_S = 0.25
BATTERY_STALE_MS = 7000
STYLE = '''
QWidget { background:#1a1a1a; color:#e5e5e5; font-family:Sans Serif; }
QLabel, QRadioButton, QCheckBox { background:transparent; }
QGroupBox { background:#242424; border:1px solid #444; border-radius:6px;
            margin-top:16px; padding:8px; font-weight:bold; }
QGroupBox::title { subcontrol-origin:margin; left:10px; padding:0 4px; }
QPushButton { background:#3a3a3a; border:1px solid #555; border-radius:4px; padding:8px; }
QPushButton:hover { background:#4a4a4a; }
QPushButton:disabled { color:#777; background:#292929; }
QLineEdit { background:#111; color:#22d3ee; border:1px solid #555; padding:5px; }
QPlainTextEdit { background:#111; border:1px solid #444; font-family:Monospace; }
QProgressBar { background:#111; border:1px solid #555; text-align:center; }
QProgressBar::chunk { background:#22d3ee; }
'''


# 3. Kiểm tra số trước khi cập nhật giao diện.
def finite_number(value):
    """Chỉ nhận số hữu hạn; loại chuỗi, bool, NaN và Infinity từ dữ liệu đầu vào."""
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError('Giá trị phải là số hữu hạn')
    return float(value)  # Đưa dữ liệu đã kiểm tra về một kiểu số thống nhất cho phần tính toán.


# 4. Đồng hồ là một QWidget tự vẽ. set_value đổi dữ liệu, update yêu cầu Qt vẽ lại.
class Gauge(QWidget):  # Đồng hồ tự vẽ dùng chung cho tốc độ tiến và tốc độ quay.
    def __init__(self, title, unit, lower, upper, signed=False):
        super().__init__()
        self.title, self.unit = title, unit
        self.lower, self.upper, self.signed = lower, upper, signed
        self.value = None
        self.setMinimumSize(150, 145)

    def set_value(self, value):
        self.value = value  # Lưu mẫu mới. Update() yêu cầu Qt gọi paintEvent ở nhịp vẽ sau.
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        side = min(self.width() - 28, self.height() - 40)
        rect = QRectF((self.width() - side) / 2, 12, side, side)
        painter.setPen(QPen(QColor('#444'), 11, Qt.SolidLine, Qt.RoundCap))
        # Qt đo góc theo 1/16 độ; cung nền dài 270 độ.
        painter.drawArc(rect, 225 * 16, -270 * 16)
        if self.value is not None:
            fraction = (self.value - self.lower) / (self.upper - self.lower)  # Đổi giá trị sang tỉ lệ độ dài cung, rồi giới hạn phần tô trong khoảng 0–1.
            fraction = max(0.0, min(1.0, fraction))
            painter.setPen(QPen(QColor(CYAN), 11, Qt.SolidLine, Qt.RoundCap))
            painter.drawArc(rect, 225 * 16, int(-270 * fraction * 16))
        painter.setPen(QColor(CYAN))
        painter.setFont(QFont('Sans Serif', 18, QFont.Bold))
        text = '--' if self.value is None else (
            f'{self.value:+.2f}' if self.signed else f'{self.value:.2f}')
        painter.drawText(rect, Qt.AlignCenter, text)  # Vẽ số đo ở giữa đồng hồ, hoặc dấu -- khi chưa có mẫu.
        painter.setPen(QColor('#ddd'))
        painter.setFont(QFont('Sans Serif', 9))
        painter.drawText(rect.adjusted(0, 42, 0, 0), Qt.AlignCenter, self.unit)
        painter.drawText(QRectF(0, self.height() - 23, self.width(), 20),
                         Qt.AlignCenter, self.title)


# 5. Bản đồ dùng QPainter có sẵn trong PyQt5 để không cần thêm pyqtgraph.
class TrajectoryMap(QWidget):  # Widget giữ ảnh bản đồ, tuyến dự kiến, vệt đã chạy, đích và pose để vẽ.
    def __init__(self):
        super().__init__()
        self.setMinimumSize(380, 350)
        self.trail = deque(maxlen=5000)  # Giới hạn bộ nhớ khi chạy lâu.
        self.pose = None
        self.target = None
        self.blocked_point = None
        self.route = []
        self._grid = None
        self.occupancy = None
        self.show_cost = False
        self._pose_key = None
        self._redraw_timer = QTimer(self)
        self._redraw_timer.setSingleShot(True)
        self._redraw_timer.setInterval(
            MAP_DISPLAY.get('SSH_POSE_REDRAW_MS', 0) if os.environ.get('SSH_CONNECTION') else 0)
        self._redraw_timer.timeout.connect(self.update)

    def set_robot_pose(self, pose):
        # Dùng cùng độ chính xác với nhãn GUI. Giữ pose mới nhất để vẽ sau.
        key = None if pose is None else (round(pose[0], 2), round(pose[1], 2), round(pose[2], 1))
        localization_changed = (self.pose is None) != (pose is None)
        self.pose = pose
        if key == self._pose_key:
            return
        self._pose_key = key
        if localization_changed or not self._redraw_timer.interval():
            self._redraw_timer.stop()
            self.update()
        elif not self._redraw_timer.isActive():
            self._redraw_timer.start()

    def set_grid(self, grid):
        # ROS đã bỏ qua bản tin /map trùng nội dung, kể cả khi stamp thay đổi.
        # Cache hai ảnh để pose, resize và checkbox chỉ yêu cầu vẽ lại.
        if grid is self._grid:
            return
        self.occupancy = None if grid is None else render_map(grid)
        self._grid = grid
        self.update()

    def set_cost_visible(self, visible):
        self.show_cost = visible
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHints(QPainter.Antialiasing | QPainter.SmoothPixmapTransform)
        painter.fillRect(self.rect(), QColor(MAP_COLORS['BACKGROUND']))
        # Gốc màn hình ở góc trên trái; gốc bản đồ ở dưới trái.
        area = QRectF(48, 25, self.width() - 70, self.height() - 65)
        points = list(self.trail) + [(0.0, 0.0)]
        if self.target is not None:
            points.append(self.target)
        low_x = math.floor(min(p[0] for p in points) / 5) * 5
        low_y = math.floor(min(p[1] for p in points) / 5) * 5
        high_x = max(20, math.ceil(max(p[0] for p in points) / 5) * 5 + 5)
        high_y = max(20, math.ceil(max(p[1] for p in points) / 5) * 5 + 5)
        rendered = self.occupancy
        if rendered is not None:
            low_x, low_y = rendered.x, rendered.y
            high_x = low_x + rendered.image.width() * rendered.resolution
            high_y = low_y + rendered.image.height() * rendered.resolution
        # Hai trục dùng chung tỉ lệ pixel/m. Căn giữa cả vùng lưới khi đổi kích thước.
        span = max(high_x - low_x, high_y - low_y)
        side = min(area.width(), area.height())
        area = QRectF(area.center().x() - side / 2, area.center().y() - side / 2, side, side)
        scale = side / span

        def screen(x, y):  # Đổi mét sang pixel. Trừ y từ đáy vì y màn hình tăng theo chiều đi xuống.
            return QPointF(area.left() + (x - low_x) * scale,
                           area.bottom() - (y - low_y) * scale)

        if rendered is not None:
            bounds = QRectF(screen(low_x, high_y), screen(high_x, low_y))
            painter.drawImage(bounds, rendered.image)
            if self.show_cost:
                painter.drawImage(bounds, rendered.cost_overlay)
        painter.setFont(QFont('Sans Serif', 8))
        grid_color = QColor(MAP_COLORS['GRID'])
        grid_color.setAlphaF(MAP_DISPLAY['GRID_ALPHA'])
        axis_color = QColor(MAP_COLORS['GRID_LABEL'])
        # Mốc theo tọa độ hệ map để nhãn lưới luôn dùng số mét nguyên.
        min_spacing = max(1.0, MAP_DISPLAY['GRID_SPACING_PX'] / scale)
        decade = 10 ** int(math.log10(min_spacing))
        step = next(multiplier * decade for multiplier in (1, 2, 5, 10)
                    if multiplier * decade >= min_spacing)
        first_x = math.ceil(low_x / step) * step
        first_y = math.ceil(low_y / step) * step
        last_x = math.floor((low_x + span) / step) * step
        last_y = math.floor((low_y + span) / step) * step

        for x in range(first_x, last_x + 1, step):
            point = screen(x, low_y)
            painter.setPen(grid_color)
            painter.drawLine(point, screen(x, low_y + span))
            painter.setPen(axis_color)
            painter.drawText(QRectF(point.x() - 24, point.y() + 3, 48, 18),
                             Qt.AlignCenter, str(x))

        for y in range(first_y, last_y + 1, step):
            point = screen(low_x, y)
            painter.setPen(grid_color)
            painter.drawLine(point, screen(low_x + span, y))
            painter.setPen(axis_color)
            painter.drawText(QRectF(area.left() - 45, point.y() - 9, 38, 18),
                             Qt.AlignRight | Qt.AlignVCenter, str(y))

        painter.setPen(axis_color)
        painter.drawText(QPointF(area.right() - 25, area.bottom() + 34), 'X (m)')
        painter.drawText(QPointF(area.left() - 39, area.top() - 10), 'Y (m)')
        path = QPainterPath()  # Vệt đã chạy nằm dưới tuyến dự kiến.
        for index, (x, y) in enumerate(self.trail):
            if index == 0:
                path.moveTo(screen(x, y))
            else:
                path.lineTo(screen(x, y))
        trail_color = QColor(MAP_COLORS['TRAIL'])
        trail_color.setAlphaF(MAP_DISPLAY['TRAIL_ALPHA'])
        painter.setPen(QPen(trail_color, MAP_DISPLAY['TRAIL_WIDTH_PX'], Qt.DotLine))
        painter.drawPath(path)
        if len(self.route) >= 2:
            route = QPainterPath(screen(*self.route[0]))
            for point in self.route[1:]:
                route.lineTo(screen(*point))
            painter.setPen(QPen(QColor(MAP_COLORS['ROUTE']), MAP_DISPLAY['ROUTE_WIDTH_PX'],
                                Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
            painter.drawPath(route)
        if self.target is not None:
            target = screen(*self.target)
            painter.setPen(QPen(QColor(MAP_COLORS['ROBOT_OUTLINE']), 2))
            painter.setBrush(QColor(MAP_COLORS['TARGET']))
            painter.drawEllipse(target, 5, 5)
        if self.blocked_point is not None and rendered is not None:
            cell = screen(*self.blocked_point)
            half = max(4, rendered.resolution * scale / 2)
            painter.setPen(QPen(QColor(MAP_COLORS['TARGET']), 2))
            painter.setBrush(Qt.NoBrush)
            painter.drawRect(QRectF(cell.x() - half, cell.y() - half, 2 * half, 2 * half))
        if self.pose is not None:
            x, y, theta = self.pose
            center = screen(x, y)
            painter.save()
            painter.translate(center)  # Đặt gốc vẽ vào tâm xe để xoay biểu tượng theo yaw và giữ tâm cố định.
            painter.rotate(-theta)  # Góc dương của robot quay ngược chiều kim đồng hồ.
            painter.setPen(QPen(QColor(MAP_COLORS['ROBOT_OUTLINE']), 2))
            painter.setBrush(QColor(MAP_COLORS['ROBOT']))
            painter.drawEllipse(QPointF(0, 0), 15, 15)
            painter.setBrush(QColor(MAP_COLORS['ROBOT_HEADING']))
            painter.drawPolygon(QPolygonF([QPointF(32, 0), QPointF(17, -6), QPointF(17, 6)]))
            painter.restore()
            painter.setPen(QColor(MAP_COLORS['ROBOT_HEADING']))
            painter.drawText(center + QPointF(-40, -25), f'{x:+.2f}, {y:+.2f} m')


# 6. Cửa sổ chính hiển thị dữ liệu và gửi lệnh motor qua MQTT.
class GoalWindow(QWidget):  # Cửa sổ chính quản lý widget, kết nối MQTT, lái tay và gọi bộ AUTO.
    auto_reply = pyqtSignal(bytes)  # Mang phản hồi phiên AUTO từ luồng MQTT về luồng Qt.
    mqtt_status = pyqtSignal(bool, str)
    encoder_received = pyqtSignal(object, object)
    imu_received = pyqtSignal(object, float)
    battery_received = pyqtSignal(int)
    drive_state_received = pyqtSignal(int, int, bool)

    def __init__(self, broker_ip, password):
        super().__init__()
        self.state = None
        self.navigator = None
        self.setWindowTitle('TARGET COORDINATES')
        self.resize(1280, 760)
        self.setStyleSheet(STYLE)
        self.build_ui()  # Tạo các widget trước khi gắn timer, callback và bắt đầu nhận dữ liệu.
        self.connected = False
        self.active_drive = None
        self.drive_source = None
        self.drive_timer = QTimer(self)
        self.drive_timer.setInterval(DRIVE_REFRESH_MS)
        self.drive_timer.timeout.connect(self.refresh_drive)  # Giữ nút lái thì timer định kỳ gửi lại lệnh để firmware biết lệnh còn hiệu lực.
        self.encoder_origin = (0, 0)
        self.encoder_zero_sample = None
        self.encoder_timer = QTimer(self)
        self.encoder_timer.setSingleShot(True)  # Timer một lần đếm thời gian từ mẫu encoder mới nhất tới lúc phải xóa hiển thị.
        self.encoder_timer.setInterval(SENSOR_STALE_MS)
        self.encoder_timer.timeout.connect(self.clear_encoder)
        self.imu_timer = QTimer(self)
        self.imu_timer.setSingleShot(True)
        self.imu_timer.setInterval(SENSOR_STALE_MS)
        self.imu_timer.timeout.connect(self.clear_imu)
        self.pwm_was_running = None
        self.drive_state_timer = QTimer(self)
        self.drive_state_timer.setSingleShot(True)
        self.drive_state_timer.setInterval(SENSOR_STALE_MS)
        self.drive_state_timer.timeout.connect(self.clear_drive_state)
        self.battery_timer = QTimer(self)
        self.battery_timer.setSingleShot(True)
        self.battery_timer.setInterval(BATTERY_STALE_MS)
        self.battery_timer.timeout.connect(self.clear_battery)
        # Paho nhận dữ liệu ở luồng nền. Signal chuyển việc sửa ô hiển thị
        # về luồng Qt, nơi các widget được tạo.
        self.encoder_received.connect(self.show_encoder, Qt.QueuedConnection)
        self.imu_received.connect(self.show_imu, Qt.QueuedConnection)
        self.battery_received.connect(self.show_battery, Qt.QueuedConnection)
        self.drive_state_received.connect(self.show_drive_state, Qt.QueuedConnection)
        self.auto_reply.connect(self.deliver_auto_reply, Qt.QueuedConnection)
        self.auto_timer = QTimer(self)
        self.auto_timer.setInterval(30)  # Mỗi 30 ms, Qt cho navigator xử lý callback ROS và kiểm tra nhịp điều khiển.
        self.auto_timer.timeout.connect(self.tick_auto)
        self.update_drive_controls()
        self.r_man.toggled.connect(self.change_drive_mode)
        QApplication.instance().installEventFilter(self)  # Cho cửa sổ nhận phím điều khiển ngay cả khi focus đang ở một widget con.
        self.connection_label.setText("Đang kết nối broker trên Pi...")

        self.mqtt_status.connect(
            self.show_mqtt_status,
            Qt.QueuedConnection
        )

        self.client = mqtt.Client()
        self.client.username_pw_set("qtcar", password)

        self.client.on_connect = self.on_mqtt_connected
        self.client.on_disconnect = self.on_mqtt_disconnected
        self.client.on_connect_fail = self.on_mqtt_connect_fail
        self.client.on_message = self.on_mqtt_message

        self.client.connect_async(broker_ip, 1883, 60)  # Yêu cầu kết nối broker ở luồng Paho. Cửa sổ tiếp tục phản hồi thao tác.
        self.client.loop_start()
        self.start_ros()

    def build_ui(self):
        root = QGridLayout(self)  # Cột trái chứa bản đồ và kết nối. Cột phải chứa số đo, điều khiển và log.
        root.setColumnStretch(0, 6)
        root.setColumnStretch(1, 4)
        root.setRowStretch(0, 1)
        map_box = QGroupBox('REAL-TIME TRAJECTORY MAP (X-Y METERS)')
        map_layout = QVBoxLayout(map_box)
        self.map = TrajectoryMap()  # Bản đồ tự vẽ nhận dữ liệu từ show_auto_map, show_auto_route và show_auto_pose.
        map_layout.addWidget(self.map, 1)
        self.map_legend = QLabel()
        self.map_legend.setWordWrap(True)
        self.map_legend.setAlignment(Qt.AlignLeft | Qt.AlignTop)
        self.map_legend.setText(' &nbsp; '.join(
            f'<span style="background-color:{MAP_COLORS[key]}">&nbsp; &nbsp;</span> {label}'
            for key, label in (('FREE', 'Ô trống'), ('OCCUPIED', 'Vật cản'),
                               ('UNKNOWN', 'Chưa quét'))))
        self.cost_checkbox = QCheckBox('Hiện vùng chi phí')
        self.cost_checkbox.toggled.connect(self.map.set_cost_visible)
        self.cost_checkbox.setEnabled(False)
        map_footer = QHBoxLayout()
        map_footer.addWidget(self.map_legend, 1)
        map_footer.addWidget(self.cost_checkbox)
        map_layout.addLayout(map_footer)
        root.addWidget(map_box, 0, 0)
        connection_box = QGroupBox('CONNECTION STATUS')  # Tách trạng thái MQTT và trạng thái dữ liệu định vị để dễ tìm chỗ đang chờ.
        connection_layout = QVBoxLayout(connection_box)
        self.connection_label = QLabel('Chưa kết nối — chỉ giao diện')
        self.data_label = QLabel('Chưa có vị trí / mất định vị')
        self.data_label.setWordWrap(True)
        self.reset_pose_button = QPushButton('Đặt lại vị trí')
        self.reset_pose_button.clicked.connect(self.reset_location)
        connection_layout.addWidget(self.connection_label)
        connection_layout.addWidget(self.data_label)
        connection_layout.addWidget(self.reset_pose_button, 0, Qt.AlignLeft)
        root.addWidget(connection_box, 1, 0)
        right = QVBoxLayout()
        self.battery_label = QLabel('nguồn: --%')
        self.battery_label.setStyleSheet('font-size:11px; color:#bbb; padding-right:4px;')
        self.battery_label.setToolTip('Mức pin UPS HAT của Raspberry Pi')
        right.addWidget(self.battery_label, 0, Qt.AlignRight)
        top = QHBoxLayout()
        gauges = QGroupBox('TELEMETRY DASHBOARD')  # Tạo hai đồng hồ, lần lượt dùng m/s và rad/s.
        gauge_layout = QVBoxLayout(gauges)
        self.g_speed = Gauge('LINEAR SPEED', 'm/s', 0, 2)
        self.g_ang = Gauge('ANGULAR VELOCITY', 'rad/s', -1, 1, True)
        gauge_layout.addWidget(self.g_speed)
        gauge_layout.addWidget(self.g_ang)
        top.addWidget(gauges, 1)
        values = QVBoxLayout()
        coordinates = QGroupBox('CURRENT COORDINATES')
        coordinate_layout = QGridLayout(coordinates)
        self.coord_labels = {}
        for row, (key, text) in enumerate([('x', 'X:'), ('y', 'Y:'), ('theta', 'θ:')]):
            coordinate_layout.addWidget(QLabel(text), row, 0)
            label = QLabel('--')
            label.setStyleSheet('color:#22d3ee; font-size:22px; font-weight:bold;')
            label.setAlignment(Qt.AlignRight)
            coordinate_layout.addWidget(label, row, 1)
            self.coord_labels[key] = label  # Lưu label theo khóa x/y/theta để callback cập nhật đúng ô.
        values.addWidget(coordinates)
        sensors = QGroupBox('SENSOR DATA')
        sensor_layout = QVBoxLayout(sensors)
        self.encoder_status_label = QLabel('Chưa có dữ liệu encoder')
        sensor_layout.addWidget(self.encoder_status_label)
        self.sensor_bars = {}
        for key, title in [('enc_l', 'Encoder trái'), ('enc_r', 'Encoder phải')]:
            sensor_layout.addWidget(QLabel(title))
            bar = QProgressBar()
            bar.setRange(0, 100000)
            bar.setValue(bar.minimum())
            bar.setFormat('Chưa có dữ liệu')
            self.sensor_bars[key] = bar  # Lưu thanh tick của từng bánh để show_encoder() cập nhật trực tiếp.
            sensor_layout.addWidget(bar)
        sensor_layout.addWidget(QLabel('Góc hướng (Yaw)'))
        self.yaw_label = QLabel('Chưa có dữ liệu')  # Hiện yaw của MPU hoặc thông báo cảm biến chưa sẵn sàng.
        self.yaw_label.setAlignment(Qt.AlignCenter)
        self.yaw_label.setStyleSheet('background:#111; border:1px solid #555; color:#22d3ee; padding:3px;')
        self.yaw_label.setToolTip('Góc quay quanh trục Z so với hướng lúc hiệu chuẩn')
        sensor_layout.addWidget(self.yaw_label)
        sensor_layout.addWidget(QLabel('PWM thực · Trái / phải'))
        self.drive_state_label = QLabel('Chưa có dữ liệu')  # Hiện PWM thực hai bánh và cờ giữ hướng từ STM32.
        self.drive_state_label.setAlignment(Qt.AlignCenter)
        self.drive_state_label.setWordWrap(True)
        sensor_layout.addWidget(self.drive_state_label)
        values.addWidget(sensors)
        top.addLayout(values, 1)
        right.addLayout(top)
        commands = QGroupBox('COMMAND & CONTROL PANEL')
        layout = QGridLayout(commands)
        self.stop_button = QPushButton('STOP')
        self.stop_button.setFixedSize(100, 100)
        self.stop_button.setStyleSheet('QPushButton { background:#b91c1c; border-radius:50px; }')
        self.stop_button.setEnabled(False)
        self.stop_button.setToolTip('Gửi lệnh dừng cả hai bánh')
        self.stop_button.clicked.connect(self.stop_drive)  # Nút đỏ kết thúc AUTO nếu đang chạy, rồi gửi lệnh dừng.
        layout.addWidget(self.stop_button, 0, 0, 3, 1)
        self.direction_buttons = {}
        for text, direction, row, column in [('▲ W', 1, 0, 2), ('▼ S', 2, 2, 2),
                                             ('◀ A', 3, 1, 1), ('▶ D', 4, 1, 3)]:
            button = QPushButton(text)
            button.setFixedSize(52, 38)
            button.setToolTip(f'Giữ để {DRIVE_LABELS[direction].lower()}, thả để dừng')
            button.pressed.connect(lambda motion=direction: self.press_direction(motion))  # Giá trị mặc định motion giữ đúng mã hướng của từng nút trong vòng lặp.
            button.released.connect(lambda motion=direction: self.release_direction(motion))  # Thả đúng nút đang điều khiển sẽ gọi hàm dừng.
            self.direction_buttons[direction] = button
            layout.addWidget(button, row, column)
        self.r_auto, self.r_man = QRadioButton('AUTO'), QRadioButton('MANUAL')
        self.mode_group = QButtonGroup(self)  # Nhóm radio cho phép chọn một trong hai chế độ. Mặc định là MANUAL.
        self.mode_group.addButton(self.r_auto)
        self.mode_group.addButton(self.r_man)
        self.r_man.setChecked(True)
        layout.addWidget(self.r_auto, 0, 4)
        layout.addWidget(self.r_man, 1, 4)

        pwm_row = QHBoxLayout()
        self.pwm_input = QSpinBox()
        self.pwm_input.setRange(0, 100)  # PWM nhập theo phần trăm, firmware nhận số nguyên 0–100.
        self.pwm_input.setValue(20)
        self.pwm_input.setSuffix(' %')
        self.pwm_input.setMaximumWidth(90)
        pwm_row.addWidget(QLabel('PWM'))
        pwm_row.addWidget(self.pwm_input)
        layout.addLayout(pwm_row, 2, 4)

        self.result_label = QLabel('MANUAL · Giữ nút hướng để chạy.')
        self.result_label.setWordWrap(True)
        layout.addWidget(self.result_label, 3, 0, 1, 5)
        self.manual_note = QLabel('Giữ nút trên màn hình hoặc W/A/S/D. Thả để dừng.')
        self.manual_note.setWordWrap(True)
        layout.addWidget(self.manual_note, 4, 0, 1, 5)

        self.auto_panel = QWidget()
        auto_layout = QGridLayout(self.auto_panel)
        auto_layout.setContentsMargins(0, 0, 0, 0)
        self.goal_x = QLineEdit()
        self.goal_y = QLineEdit()
        self.goal_x.setPlaceholderText('X (m)')
        self.goal_y.setPlaceholderText('Y (m)')
        self.goal_x.setAccessibleName('Tọa độ đích X (m)')
        self.goal_y.setAccessibleName('Tọa độ đích Y (m)')
        self.goal_x.textChanged.connect(self.clear_auto_preview)  # Sửa X hoặc Y sẽ làm mất hiệu lực tuyến đã xem khi đang rảnh.
        self.goal_y.textChanged.connect(self.clear_auto_preview)
        self.preview_button = QPushButton('Xem tuyến')
        self.preview_button.clicked.connect(self.preview_auto)  # Xem tuyến tính trước đường tới đích để hiển thị.
        self.run_button = QPushButton('Chạy AUTO')
        self.run_button.clicked.connect(self.run_auto)  # Chạy AUTO mở phiên chạy của tuyến hiện tại.
        auto_layout.addWidget(self.goal_x, 0, 0)
        auto_layout.addWidget(self.goal_y, 0, 1)
        auto_layout.addWidget(self.preview_button, 1, 0)
        auto_layout.addWidget(self.run_button, 1, 1)
        layout.addWidget(self.auto_panel, 4, 0, 1, 5)
        right.addWidget(commands)
        logs = QGroupBox('SYSTEM LOG')
        log_layout = QVBoxLayout(logs)
        self.txt_log = QPlainTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setMaximumBlockCount(500)  # Giữ số dòng log hữu hạn khi GUI chạy lâu.
        self.txt_log.setMaximumHeight(110)
        log_layout.addWidget(self.txt_log)
        right.addWidget(logs)
        root.addLayout(right, 0, 1, 2, 1)

    def update_drive_controls(self):
        manual_enabled = self.connected and self.r_man.isChecked()  # Chỉ mở nút hướng và ô PWM khi đang lái tay và có kết nối.
        for widget in (*self.direction_buttons.values(), self.pwm_input):
            widget.setEnabled(manual_enabled)
        self.stop_button.setEnabled(self.connected)
        auto = self.r_auto.isChecked()
        self.auto_panel.setVisible(auto)
        self.manual_note.setVisible(not auto)
        nav = self.navigator
        idle = nav is not None and nav.token is None  # Navigator rảnh khi đã khởi tạo và chưa giữ mã phiên AUTO.
        self.reset_pose_button.setEnabled(idle)
        for widget in (self.goal_x, self.goal_y):
            widget.setEnabled(auto and idle)
        localized = idle and nav.pose is not None
        ready = localized and nav.pending_plan is None
        self.preview_button.setEnabled(auto and ready)
        self.run_button.setEnabled(bool(auto and ready and self.connected and len(nav.route) >= 2))

    def change_drive_mode(self, manual):
        if self.navigator is not None:  # Kết thúc AUTO cũ trước khi đổi chế độ.
            self.navigator.abort()
            self.navigator.publish_route([])
        if self.connected:
            self.halt_drive()
        if manual:
            self.show_auto_report('MANUAL · Giữ nút hướng để chạy.')
            return
        if self.navigator is not None or self.start_ros():
            self.show_auto_report('AUTO · Nhập tọa độ theo map, rồi bấm Xem tuyến.')

    def start_ros(self):
        # Đọc map và TF ngay khi mở GUI, kể cả lúc đang chọn MANUAL.
        try:
            from auto_navigation import AutoNavigation
            self.navigator = AutoNavigation(self.publish_auto, self.show_auto_report,
                                            self.show_auto_map, self.show_auto_pose,
                                            self.show_auto_route, self.show_plan_error)
        except ImportError:
            self.show_auto_pose(None, 'Mở GUI sau khi source /opt/ros/jazzy/setup.bash trong WSL.')
            return False
        except RuntimeError as exc:
            self.show_auto_pose(None, str(exc))
            return False
        self.auto_timer.start()
        self.update_drive_controls()
        return True

    def tick_auto(self):
        self.navigator.tick(allow_dock_reset=not (self.active_drive or self.pwm_was_running))

    def reset_location(self):
        nav = self.navigator
        if nav is None:
            return
        if self.active_drive or self.pwm_was_running or nav.token is not None:
            QMessageBox.information(self, 'Đặt lại vị trí', 'Dừng xe trước khi đặt lại vị trí.')
            return
        dialog = QDialog(self)
        dialog.setWindowTitle('Đặt lại vị trí')
        form = QFormLayout(dialog)
        hint = QLabel('Nhập vị trí gần đúng của tâm trục hai bánh trên map và hướng mũi xe. '
                      'Góc 0° theo +X, góc +90° theo +Y.')
        hint.setWordWrap(True)
        form.addRow(hint)
        fields = [QLineEdit(dialog) for _ in range(3)]
        for label, field in zip(('X (m)', 'Y (m)', 'Góc θ (°)'), fields):
            form.addRow(label, field)
        error = QLabel()
        error.setWordWrap(True)
        form.addRow(error)
        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel, parent=dialog)
        form.addRow(buttons)

        def send_initial_pose():
            if self.active_drive or self.pwm_was_running:
                error.setText('Dừng xe trước khi đặt lại vị trí.')
                return
            try:
                values = tuple(float(field.text().strip().replace(',', '.')) for field in fields)
            except ValueError:
                error.setText('Nhập đủ X, Y và góc θ.')
                return
            try:
                nav.reset_location(*values)
            except ValueError as exc:
                error.setText(str(exc))
            else:
                self.map.trail.clear()
                dialog.accept()

        buttons.accepted.connect(send_initial_pose)
        buttons.rejected.connect(dialog.reject)
        dialog.exec_()

    def publish_auto(self, payload, qos):
        return (self.connected and self.client.is_connected()
                and self.client.publish(DRIVE_TOPIC, payload, qos=qos, retain=False).rc  # Gửi lệnh TEST qua MQTT.
                == mqtt.MQTT_ERR_SUCCESS)

    def deliver_auto_reply(self, payload):
        if self.navigator is not None:
            try:
                self.navigator.bridge_reply(payload)  # Xử lý ACK trên luồng giao diện Qt.
            except (ValueError, OSError) as exc:
                self.navigator.abort(str(exc))

    def show_auto_report(self, text):
        self.result_label.setText(text)  # Hàm nhận báo cáo AUTO cập nhật dòng trạng thái rồi tính lại quyền bấm nút.
        self.log(text)
        self.update_drive_controls()

    def show_auto_map(self, grid):
        self.map_legend.setVisible(grid is not None)
        self.cost_checkbox.setEnabled(grid is not None)
        self.map.set_grid(grid)

    def show_auto_pose(self, pose, reason=''):
        was_localized = self.map.pose is not None
        if pose is None:
            text = 'Chưa có vị trí / mất định vị'
            self.data_label.setText(f'{text} · {reason}' if reason else text)
            self.map.set_robot_pose(None)
            for label in self.coord_labels.values():
                label.setText('--')
        else:
            x, y, angle = pose
            self.data_label.setText('Định vị: map → base_link')
            angle = math.degrees(angle)  # Pose ROS dùng radian, còn nhãn và biểu tượng trên Qt dùng độ.
            self.coord_labels['x'].setText(f'{x:+.2f} m')
            self.coord_labels['y'].setText(f'{y:+.2f} m')
            self.coord_labels['theta'].setText(f'{angle:+.1f}°')
            trail = self.map.trail
            if not trail or math.dist(trail[-1], (x, y)) >= 0.005:
                trail.append((x, y))  # Chỉ thêm vị trí khi xe dịch chuyển đủ để tránh dày điểm khi đứng yên.
            self.map.set_robot_pose((x, y, angle))
        if was_localized != (pose is not None):
            self.update_drive_controls()

    def show_auto_route(self, route):
        self.map.route = list(route)
        self.map.blocked_point = None
        self.map.target = route[-1] if route else None  # Điểm cuối là đích. Tuyến rỗng thì bỏ dấu đích.
        if route:
            self.map.trail.clear()
        self.map.update()
        self.update_drive_controls()

    def clear_auto_preview(self):  # Hủy cả yêu cầu đang tính khi người dùng sửa tọa độ.
        nav = self.navigator
        if nav is not None and nav.token is None and (nav.pending_plan is not None or self.map.target is not None):
            nav.publish_route([])
            self.show_auto_report('Tọa độ đã đổi. Bấm Xem tuyến để cập nhật.')

    def preview_auto(self):  # Đọc hai ô, chấp nhận dấu phẩy thập phân và kiểm tra X/Y đều hữu hạn.
        try:
            goal = tuple(finite_number(float(field.text().strip().replace(',', '.')))
                         for field in (self.goal_x, self.goal_y))
        except ValueError:
            self.show_auto_report('Nhập cả X và Y bằng mét.')
            return
        try:
            self.navigator.plan(goal)  # Bắt đầu tính tuyến với X/Y theo mét trong frame map.
        except ValueError as exc:
            self.show_plan_error(goal, exc)

    def show_plan_error(self, goal, error):
        grid = self.navigator.grid
        if grid is not None:
            if grid.contains(goal):
                self.map.target = goal
            self.map.blocked_point = getattr(error, 'blocking_point', None)
            self.map.update()
        self.show_auto_report(str(error))

    def run_auto(self):
        if self.r_auto.isChecked() and self.connected and self.navigator is not None:
            try:
                self.navigator.start()  # Mở phiên chạy tuyến đang hiển thị.
            except (ValueError, OSError) as exc:
                self.show_auto_report(str(exc))

    def press_direction(self, direction, source='mouse'):
        if not self.r_man.isChecked() or not self.connected:
            return

        self.pwm_input.interpretText()  # Áp dụng số đang gõ trước khi lấy PWM. Giá trị 0 dẫn tới dừng.
        pwm = self.pwm_input.value()
        if pwm == 0:
            if self.active_drive is not None:
                self.halt_drive()
            self.direction_buttons[direction].setDown(False)
            self.result_label.setText('Nhập PWM lớn hơn 0% để chạy.')
            return

        result = self.publish_drive(direction, pwm)
        if result != mqtt.MQTT_ERR_SUCCESS:
            self.clear_drive()
            self.direction_buttons[direction].setDown(False)
            self.result_label.setText(f'Lỗi gửi MQTT: {result}')
            return

        if self.active_drive is not None and self.active_drive[0] != direction:
            self.direction_buttons[self.active_drive[0]].setDown(False)
        self.encoder_zero_sample = None
        self.active_drive = (direction, pwm)  # Ghi lại lệnh và nguồn thao tác để timer gửi lặp và nhận biết lúc thả.
        self.drive_source = source
        self.direction_buttons[direction].setDown(True)
        self.drive_timer.start()
        text = f'{DRIVE_LABELS[direction]} · Đã gửi PWM {pwm}%'
        self.result_label.setText(text)
        self.log(text)

    def release_direction(self, direction, source='mouse'):  # Chỉ dừng khi thao tác thả khớp cả hướng và nguồn của lệnh đang chạy.
        if (self.active_drive is not None and self.active_drive[0] == direction
                and self.drive_source == source):
            self.halt_drive()

    def publish_drive(self, direction, pwm):
        if not self.connected or not self.client.is_connected():
            return mqtt.MQTT_ERR_NO_CONN

        # Lệnh chạy được gửi lại theo timer. STOP được broker xác nhận.
        qos = 1 if direction == 0 else 0  # Lệnh dừng dùng QoS 1. lệnh chạy được gửi lặp.
        payload = f"DRIVE,{direction},{pwm}\n"  # Đóng gói hướng và PWM thành chuỗi giao thức mà bridge kiểm tra.
        return self.client.publish(DRIVE_TOPIC, payload, qos=qos, retain=False).rc

    def refresh_drive(self):  # Gửi lại lệnh đang giữ. Dừng nếu nút chuột đã thả hoặc đường gửi bị lỗi.
        if self.active_drive is None:
            return
        if self.drive_source == 'mouse' and not self.direction_buttons[self.active_drive[0]].isDown():
            self.halt_drive()
            return

        if self.publish_drive(*self.active_drive) != mqtt.MQTT_ERR_SUCCESS:
            self.clear_drive()
            self.result_label.setText("Mất đường gửi lệnh chạy.")

    def clear_drive(self):
        self.drive_timer.stop()  # Ngừng gửi lặp và xóa trạng thái nút đang giữ.
        if self.active_drive is not None:
            self.direction_buttons[self.active_drive[0]].setDown(False)
        self.active_drive = None
        self.drive_source = None

    def stop_drive(self):
        if self.navigator is not None:
            self.navigator.cancel_plan()
            self.navigator.abort()
            self.update_drive_controls()
        self.halt_drive(zero_reference=True)  # Dừng và yêu cầu đặt lại mốc hiển thị.

    def halt_drive(self, zero_reference=False):
        self.clear_drive()
        # Only the red STOP action requests a new yaw and encoder reference.
        result = self.publish_drive(0, 0 if zero_reference else 1)  # 0,0 yêu cầu dừng và đặt lại mốc hiển thị; 0,1 dùng khi dừng thông thường.
        if result == mqtt.MQTT_ERR_SUCCESS:
            if zero_reference:
                self.encoder_zero_sample = (None, monotonic())  # Hẹn lấy mốc tick sau khi nhận mẫu cho thấy bánh đứng yên.
            text = 'Đã gửi STOP' if zero_reference else 'Đã gửi lệnh dừng.'
        else:
            text = f"Không gửi được lệnh dừng qua MQTT: {result}"
        self.result_label.setText(text)
        self.log(text)


    # 9. Hàm hiển thị dành cho dữ liệu thật sau này. Không tự sinh số liệu.
    # Chỉ gọi từ luồng giao diện (hoặc qua Signal nếu nhận ở luồng nền).
    def apply_state(self, data):  # Cập nhật tốc độ và cảm biến. Tọa độ hiển thị chỉ lấy từ TF.
        checked = {key: finite_number(data[key]) for key in ('x', 'y', 'theta', 'v', 'w')}
        if max(abs(checked['x']), abs(checked['y'])) > 10000:
            raise ValueError('Vị trí vượt phạm vi hiển thị')
        checked.update({key: finite_number(data[key]) for key in ('enc_l', 'enc_r', 'imu')
                        if key in data})
        data = checked
        self.state = dict(data)
        self.g_speed.set_value(abs(data['v']))  # Đồng hồ tiến hiển thị độ lớn tốc độ; đồng hồ quay giữ dấu.
        self.g_ang.set_value(data['w'])
        for key, bar in self.sensor_bars.items():
            if key not in data:
                bar.setValue(bar.minimum())
                bar.setFormat('Chưa có dữ liệu')
            else:
                self.set_encoder_value(key, int(data[key]))
        if not self.imu_timer.isActive():  # Ưu tiên mẫu IMU nhận trực tiếp, dùng yaw trong state khi luồng riêng đã hết hạn.
            if 'imu' in data:
                yaw = (data['imu'] + 180) % 360 - 180
                self.yaw_label.setText(f'{yaw:+.2f}°')
            else:
                self.clear_imu()

    def set_encoder_value(self, key, count):  # Giới hạn thanh đồ họa theo độ lớn tick, nhưng chữ vẫn hiện số có dấu.
        bar = self.sensor_bars[key]
        bar.setValue(min(bar.maximum(), abs(count)))
        bar.setFormat(f'{count} ticks')

    def show_encoder(self, left, right):
        if not self.connected:
            return

        if self.navigator is not None:
            self.navigator.set_sample('encoder', (left, right))  # AUTO dùng tick gốc, chưa trừ mốc hiển thị.

        if self.encoder_zero_sample is not None:
            counts = (left, right)
            previous_counts, still_since = self.encoder_zero_sample
            now = monotonic()
            if counts != previous_counts:
                self.encoder_zero_sample = (counts, now)
            elif now - still_since >= ENCODER_ZERO_STILL_S:
                # Only change the display origin. Odometry uses the raw MQTT counts.
                self.encoder_origin = counts  # Khi hai tick giữ nguyên đủ lâu, lấy mẫu đó làm mốc trên dashboard.
                self.encoder_zero_sample = None

        origin_left, origin_right = self.encoder_origin
        self.set_encoder_value('enc_l', left - origin_left)
        self.set_encoder_value('enc_r', right - origin_right)
        if not self.encoder_timer.isActive():
            self.encoder_status_label.setText('Đang nhận dữ liệu encoder')
            self.connection_label.setText('Đã kết nối broker trên Pi. STM32 đang trả số đếm.')
        self.encoder_timer.start()  # Mỗi mẫu mới khởi động lại bộ đếm thời gian chờ encoder.

    def clear_encoder(self):  # Xóa dữ liệu và mốc hiển thị khi encoder hết hạn hoặc MQTT mất kết nối.
        self.encoder_zero_sample = None
        self.encoder_origin = (0, 0)
        self.encoder_timer.stop()
        self.encoder_status_label.setText('Chưa có dữ liệu encoder')
        for key in ('enc_l', 'enc_r'):
            bar = self.sensor_bars[key]
            bar.setValue(bar.minimum())
            bar.setFormat('Chưa có dữ liệu')
        if self.connected:
            self.connection_label.setText('Đã kết nối broker trên Pi. Đang chờ dữ liệu STM32.')

    def show_imu(self, value, received_at):
        if not self.connected:
            return

        if self.navigator is not None:
            self.navigator.set_sample('imu', value, mqtt_received_at=received_at)
        self.yaw_label.setText(value if isinstance(value, str) else f'{value:+.2f}°')
        self.imu_timer.start()  # Chờ mẫu IMU kế tiếp. Hết hạn thì clear_imu() đưa nhãn về chưa có dữ liệu.

    def show_drive_state(self, left, right, heading_active):
        if not self.connected:
            return

        if self.navigator is not None:
            self.navigator.set_sample('pwm', (left, right, heading_active))  # PWM gốc theo phần nghìn, chia 10 để ra %.
        heading_text = 'Bật' if heading_active else 'Tắt'
        self.drive_state_label.setText(
            f'{left / 10:.1f}% / {right / 10:.1f}% · Giữ yaw: {heading_text}'
        )
        running = left != 0 or right != 0  # Phát hiện chuyển từ có PWM sang cả hai bằng 0 để ghi log.
        if self.pwm_was_running and not running:
            self.log('STM32 báo PWM hai bánh đã về 0%.')
        self.pwm_was_running = running
        self.drive_state_timer.start()

    def clear_drive_state(self):  # Xóa số đo PWM và cờ nhớ lần trước khi trạng thái đã cũ.
        self.drive_state_timer.stop()
        self.pwm_was_running = None
        self.drive_state_label.setText('Chưa có dữ liệu')

    def clear_imu(self):  # Dừng timer và xóa số đo yaw cũ.
        self.imu_timer.stop()
        self.yaw_label.setText('Chưa có dữ liệu')

    def show_battery(self, percent):  # Cập nhật phần trăm pin khi có kết nối và làm mới thời hạn của mẫu.
        if not self.connected:
            return
        self.battery_label.setText(f'nguồn: {percent}%')
        self.battery_timer.start()

    def clear_battery(self):  # Thay số phần trăm cũ bằng -- khi dữ liệu hết hạn.
        self.battery_timer.stop()
        self.battery_label.setText('nguồn: --%')

    def on_mqtt_message(self, client, userdata, message):
        if message.retain:  # Bỏ bản tin broker lưu lại để tránh dùng số đo cũ khi vừa kết nối.
            return

        if message.topic == BATTERY_TOPIC:  # Chỉ phát signal pin nếu payload khớp mẫu phần trăm.
            if BATTERY_REPLY.fullmatch(message.payload.strip()):
                self.battery_received.emit(int(message.payload))
            return

        if message.topic == DRIVE_STATE_TOPIC:
            if message.payload.startswith(b'TEST,') and len(message.payload) <= 128:
                self.auto_reply.emit(message.payload)  # Chuyển phản hồi từ luồng MQTT sang Qt.
                return
            match = DRIVE_STATE_REPLY.fullmatch(message.payload)  # Tách giá trị PWM trái/phải và cờ giữ hướng, rồi kiểm tra giới hạn trước khi emit.
            if match:
                left, right = int(match[1]), int(match[2])
                if max(left, right) <= 1000:
                    self.drive_state_received.emit(left, right, match[3] == b'1')
            return

        if message.topic == IMU_TOPIC:
            received_at = monotonic()  # Ghi mốc MQTT trước khi chuyển signal sang hàng đợi Qt.
            match = IMU_REPLY.fullmatch(message.payload)
            if match:
                payload = match[1]
                if payload in IMU_STATE_TEXT:
                    self.imu_received.emit(IMU_STATE_TEXT[payload], received_at)
                else:
                    yaw_centidegrees = int(payload)  # STM32 gửi số nguyên phần trăm độ. Chia cho 100 trước khi báo cho Qt.
                    if -18000 <= yaw_centidegrees < 18000:
                        self.imu_received.emit(yaw_centidegrees / 100, received_at)
            return

        if message.topic != ENCODER_TOPIC or len(message.payload) > 46:
            return

        try:
            kind, left, right = message.payload.split(b',')  # Gói encoder có tiền tố ENC và hai tick có dấu, theo thứ tự trái rồi phải.
            if kind != b'ENC':
                return
            left, right = int(left), int(right)
        except ValueError:
            return

        self.encoder_received.emit(left, right)

    def log(self, text):  # Thêm giờ máy hiện tại vào từng dòng log để dò theo trình tự sự kiện.
        self.txt_log.appendPlainText(f'[{datetime.now():%H:%M:%S}] {text}')
    def on_mqtt_connected(self, client, userdata, flags, rc):
        if rc == 0:
            client.subscribe(ENCODER_TOPIC, qos=0)  # Chỉ đăng ký các topic telemetry sau khi broker chấp nhận đăng nhập.
            client.subscribe(IMU_TOPIC, qos=0)
            client.subscribe(DRIVE_STATE_TOPIC, qos=0)
            client.subscribe(BATTERY_TOPIC, qos=0)
            self.mqtt_status.emit(
                True,
                "Đã kết nối broker trên Pi — chưa xác nhận STM32"
            )
        else:
            self.mqtt_status.emit(
                False,
                f"Broker từ chối kết nối, mã lỗi: {rc}"
            )

    def on_mqtt_disconnected(self, client, userdata, rc):  # Paho báo đã mất kết nối. Signal đưa trạng thái về cửa sổ.
        self.mqtt_status.emit(False, "Đã mất kết nối broker")

    def on_mqtt_connect_fail(self, client, userdata):  # Kết nối chưa thành công. Cửa sổ báo đang thử lại.
        self.mqtt_status.emit(False, "Chưa kết nối được broker — đang thử lại")

    def show_mqtt_status(self, connected, text):
        self.connected = connected
        self.connection_label.setText(text)
        self.update_drive_controls()
        if not connected:
            if self.navigator is not None:
                self.navigator.abort('AUTO đã dừng do mất kết nối MQTT.' if self.navigator.token else None)
                self.navigator.samples.clear()  # Khi mất broker, mẫu cũ bị bỏ để lần AUTO sau phải chờ telemetry mới.
                self.navigator.imu_mqtt_received_at = None
            self.clear_drive()
            self.clear_encoder()
            self.clear_imu()
            self.clear_battery()
            self.clear_drive_state()
        self.log(text)

    def eventFilter(self, watched, event):
        kind = event.type()
        if (kind in (QEvent.KeyPress, QEvent.KeyRelease) and isinstance(watched, QWidget)
                and watched.window() is self and self.r_man.isChecked() and self.connected):
            direction = DRIVE_KEYS.get(event.key())  # Đổi phím W/A/S/D thành hướng. Bỏ auto-repeat vì timer tự gửi lại lệnh.
            if direction is not None:
                if event.isAutoRepeat():
                    return True
                if kind == QEvent.KeyRelease:
                    self.release_direction(direction, 'keyboard')
                    return True
                if self.isActiveWindow() and not event.modifiers() & (
                    Qt.ControlModifier | Qt.AltModifier | Qt.MetaModifier
                ):
                    self.press_direction(direction, 'keyboard')
                    return True
        return super().eventFilter(watched, event)

    def event(self, event):  # Khi cửa sổ mất focus hoặc bị ẩn, dừng thao tác lái tay đang giữ.
        if (event.type() in (QEvent.WindowDeactivate, QEvent.Hide)
                and getattr(self, 'active_drive', None) is not None):
            self.halt_drive()
        return super().event(event)

    def closeEvent(self, event):
        if self.navigator is not None:
            self.auto_timer.stop()
            self.navigator.close()  # Kết thúc phiên, đóng tài nguyên ROS và log trước khi thoát GUI.
        if self.active_drive is not None:
            self.halt_drive()
        self.client.disconnect()
        self.client.loop_stop()  # Dừng luồng Paho sau khi yêu cầu ngắt MQTT.
        event.accept()

# 10. Điểm bắt đầu: tạo ứng dụng, mở cửa sổ, chờ người dùng thao tác.
def main():
    app = QApplication(sys.argv)  # Khởi tạo Qt trước khi tạo hộp nhập IP và mật khẩu broker.
    dialog = QDialog()
    dialog.setWindowTitle("Kết nối MQTT")
    layout = QFormLayout(dialog)

    broker_input = QLineEdit(DEFAULT_BROKER_IP)
    layout.addRow("IP của Pi", broker_input)
    password_input = QLineEdit()
    password_input.setEchoMode(QLineEdit.Password)  # Ẩn chữ trong ô nhập mật khẩu.
    layout.addRow("Mật khẩu MQTT của qtcar", password_input)

    def accept_connection():
        try:
            ip_address(broker_input.text().strip())  # Kiểm tra địa chỉ IP trước khi chấp nhận mở cửa sổ điều khiển.
        except ValueError:
            QMessageBox.warning(
                dialog, "IP không hợp lệ", "Nhập địa chỉ IP của Pi."
            )
            broker_input.setFocus()
            broker_input.selectAll()
            return
        dialog.accept()

    buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
    buttons.button(QDialogButtonBox.Ok).setText("Kết nối")
    buttons.button(QDialogButtonBox.Cancel).setText("Hủy")
    buttons.accepted.connect(accept_connection)
    buttons.rejected.connect(dialog.reject)
    layout.addRow(buttons)

    dialog.adjustSize()

    # Nếu có nhiều màn hình, dùng màn hình đang có con trỏ chuột.
    screen = app.screenAt(QCursor.pos()) or app.primaryScreen()
    if screen is not None:
        frame = dialog.frameGeometry()
        frame.moveCenter(screen.availableGeometry().center())
        dialog.move(frame.topLeft())

    password_input.setFocus()
    if dialog.exec_() != QDialog.Accepted:
        return

    window = GoalWindow(broker_input.text().strip(), password_input.text())  # Đưa IP và mật khẩu người dùng vừa nhập cho cửa sổ chính.
    window.show()

    sys.exit(app.exec_())  # Chạy vòng sự kiện Qt để nhận thao tác, timer và signal từ MQTT.


if __name__ == '__main__':
    main()
