"""Ước lượng vị trí xe hai bánh chủ động từ tick đọc qua MQTT."""

from collections import deque
import getpass
import math
import os
import re
from threading import Lock
from time import monotonic

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import paho.mqtt.client as mqtt
import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


ENCODER_TOPIC = 'car/telemetry/encoder'
ENCODER_REPLY = re.compile(rb'ENC,(-?[0-9]{1,19}),(-?[0-9]{1,19})\n')
ENCODER_MAX_GAP_S = 1.0


class WheelOdometry:
    """Đổi số đếm cộng dồn thành vị trí và vận tốc trong mặt phẳng."""

    def __init__(self, diameter, separation, left_ticks_per_rev, right_ticks_per_rev):
        circumference = math.pi * diameter
        self.left_m_per_tick = circumference / left_ticks_per_rev
        self.right_m_per_tick = circumference / right_ticks_per_rev
        self.separation = separation
        self.x = self.y = self.yaw = 0.0
        self.previous = None

    def update(self, left_ticks, right_ticks, received_at):
        previous = self.previous
        self.previous = left_ticks, right_ticks, received_at
        if previous is None:
            return 0.0, 0.0

        dt = received_at - previous[2]
        if not 0.0 < dt <= ENCODER_MAX_GAP_S:
            return 0.0, 0.0

        left = (left_ticks - previous[0]) * self.left_m_per_tick
        right = (right_ticks - previous[1]) * self.right_m_per_tick
        distance = (left + right) / 2.0
        turn = (right - left) / self.separation  # Hiệu quãng đường hai bánh chia khoảng cách tâm bánh.

        # Tích phân theo cung tròn. Khi đi thẳng, chord bằng distance.
        half_turn = turn / 2.0
        chord = distance if half_turn == 0.0 else distance * math.sin(half_turn) / half_turn
        self.x += chord * math.cos(self.yaw + half_turn)
        self.y += chord * math.sin(self.yaw + half_turn)
        self.yaw = (self.yaw + turn + math.pi) % math.tau - math.pi
        return distance / dt, turn / dt


class OdometryNode(Node):
    def __init__(self):
        super().__init__('odometry_node')
        diameter = self.declare_parameter('wheel_diameter_m', 0.0).value
        separation = self.declare_parameter('wheel_separation_m', 0.0).value
        left_ticks = self.declare_parameter('left_ticks_per_rev', 1320).value
        right_ticks = self.declare_parameter('right_ticks_per_rev', 1318).value
        self.mqtt_host = self.declare_parameter('mqtt_host', '127.0.0.1').value
        self.mqtt_port = self.declare_parameter('mqtt_port', 1883).value
        if not all(math.isfinite(value) and value > 0
                   for value in (diameter, separation, left_ticks, right_ticks)):
            raise ValueError('Nhập đường kính bánh và khoảng cách tâm hai bánh (m), tick/vòng > 0.')

        self.wheels = WheelOdometry(diameter, separation, left_ticks, right_ticks)
        self.publisher = self.create_publisher(Odometry, '/odom', 10)
        self.transforms = TransformBroadcaster(self)
        self.samples = deque(maxlen=32)
        self.samples_lock = Lock()
        self.need_baseline = True
        self.create_timer(0.025, self.process_samples)

        if hasattr(mqtt, 'CallbackAPIVersion'):
            self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
        else:
            self.client = mqtt.Client()
        self.client.on_connect = self.on_connect
        self.client.on_disconnect = self.on_disconnect
        self.client.on_message = self.on_message

    def start_mqtt(self, password):
        self.client.username_pw_set('qtcar', password)
        self.client.connect_async(self.mqtt_host, self.mqtt_port, 60)
        self.client.loop_start()

    def reset_input(self):
        with self.samples_lock:
            self.samples.clear()
            self.need_baseline = True

    def on_connect(self, client, userdata, flags, reason_code, properties=None):
        self.reset_input()
        if reason_code == 0:
            client.subscribe(ENCODER_TOPIC, qos=0)
            self.get_logger().info(f'Đã kết nối MQTT. Đang nghe {ENCODER_TOPIC}.')
        else:
            self.get_logger().error(f'Broker từ chối đăng nhập: {reason_code}')

    def on_disconnect(self, client, userdata, *args):
        self.reset_input()

    def on_message(self, client, userdata, message):
        if message.retain:
            return
        match = ENCODER_REPLY.fullmatch(message.payload)
        if match is None:
            return

        left, right = map(int, match.groups())
        if not (-(1 << 63) <= left < (1 << 63) and -(1 << 63) <= right < (1 << 63)):
            return

        received_at = monotonic()
        stamp = self.get_clock().now().to_msg()
        with self.samples_lock:
            self.samples.append((left, right, received_at, stamp))  # Chuyển mẫu từ callback MQTT sang hàng đợi của ROS.

    def process_samples(self):
        with self.samples_lock:
            if self.need_baseline:
                self.wheels.previous = None  # Mẫu đầu sau kết nối lại dùng làm mốc tick mới.
                self.need_baseline = False
            samples = tuple(self.samples)
            self.samples.clear()

        for left, right, received_at, stamp in samples:
            velocity, omega = self.wheels.update(left, right, received_at)
            self.publish_odometry(stamp, velocity, omega)

    def publish_odometry(self, stamp, velocity, omega):
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.wheels.x
        odom.pose.pose.position.y = self.wheels.y
        odom.pose.pose.orientation.z = math.sin(self.wheels.yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.wheels.yaw / 2.0)
        odom.twist.twist.linear.x = velocity
        odom.twist.twist.angular.z = omega
        # Giá trị khởi đầu cho odometry bánh. Đo thực tế trước khi dùng để ghép cảm biến.
        for index, variance in zip((0, 7, 14, 21, 28, 35),
                                   (0.05, 0.05, 1e6, 1e6, 1e6, 0.10)):
            odom.pose.covariance[index] = variance
        for index, variance in zip((0, 7, 14, 21, 28, 35),
                                   (0.02, 1e6, 1e6, 1e6, 1e6, 0.05)):
            odom.twist.covariance[index] = variance

        transform = TransformStamped()
        transform.header = odom.header
        transform.child_frame_id = odom.child_frame_id
        transform.transform.translation.x = self.wheels.x
        transform.transform.translation.y = self.wheels.y
        transform.transform.rotation = odom.pose.pose.orientation
        self.publisher.publish(odom)
        self.transforms.sendTransform(transform)  # Pose này cũng phát lên /odom ở dòng trên.


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        try:
            node = OdometryNode()
        except ValueError as error:
            print(f'Odometry: {error}')
            return 1

        password = os.environ.get('CAR_MQTT_PASSWORD')
        if password is None:
            password = getpass.getpass('Mật khẩu MQTT của qtcar: ')
        node.start_mqtt(password)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.client.disconnect()
            node.client.loop_stop()
            node.destroy_node()
        rclpy.try_shutdown()

    return 0


if __name__ == '__main__':
    raise SystemExit(main())
