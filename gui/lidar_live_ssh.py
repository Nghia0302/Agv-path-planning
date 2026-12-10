"""Xem LiDAR trên RViz qua SSH khi WSL không nhận trực tiếp ROS 2 từ Pi."""

import argparse
import base64
import shlex
import subprocess

import rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan


REMOTE_SENDER = r'''
import base64
import select
import sys

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

rclpy.init()
node = rclpy.create_node('lidar_ssh_sender')

def send_scan(raw_scan):
    # raw=True cung cấp bản tin ROS đã tuần tự hóa dưới dạng bytes.
    # Base64 giữ mỗi bản tin trên một dòng để đi qua stdout của SSH.
    sys.stdout.buffer.write(b'SCAN ' + base64.b64encode(raw_scan) + b'\n')
    sys.stdout.buffer.flush()

node.create_subscription(LaserScan, '/scan', send_scan, qos_profile_sensor_data, raw=True)
print('Pi đang chờ /scan từ LiDAR...', file=sys.stderr, flush=True)
try:
    while rclpy.ok():
        # Khi laptop đóng stdin của phiên SSH, dừng node đọc trên Pi.
        if select.select([sys.stdin.buffer], [], [], 0)[0] and not sys.stdin.buffer.read1(1024):
            break
        rclpy.spin_once(node, timeout_sec=0.2)
except BrokenPipeError:
    pass
finally:
    node.destroy_node()
    rclpy.try_shutdown()
'''


def receive_scans(ssh_target, publish, clock=None):
    remote = 'source /opt/ros/jazzy/setup.bash && exec python3 -u -c ' + shlex.quote(REMOTE_SENDER)
    command = ['ssh', '-T', '--', ssh_target, shlex.join(['bash', '-lc', remote])]

    with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE) as connection:
        received_scan = False
        try:
            for line in connection.stdout:
                if not line.startswith(b'SCAN '):
                    continue
                scan = deserialize_message(base64.b64decode(line[5:]), LaserScan)  # Giải mã dòng nhận qua SSH thành LaserScan.
                if clock is not None:  # Tùy chọn lấy mốc thời gian theo máy WSL.
                    # The driver stamps the start of acquisition and transmits the completed scan.
                    scan.header.stamp = (clock.now() - Duration(seconds=scan.scan_time)).to_msg()
                publish(scan)
                if not received_scan:
                    print('Đã nhận scan thật. Trong RViz chọn topic /scan_live.', flush=True)
                    received_scan = True
        finally:
            connection.stdin.close()
            try:
                connection.wait(timeout=2)
            except subprocess.TimeoutExpired:
                connection.terminate()

    return connection.returncode


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pi', help='Địa chỉ SSH của Pi, ví dụ zeus@192.168.1.17')
    parser.add_argument('--local-clock', action='store_true',
                        help='Estimate scan timestamps on the local clock for mapping with local odometry')
    args = parser.parse_args()

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('lidar_ssh_receiver')
    publisher = node.create_publisher(LaserScan, '/scan_live', qos_profile_sensor_data)  # Phát lại /scan_live cho SLAM và AUTO.
    try:
        clock = node.get_clock() if args.local_clock else None
        return receive_scans(args.pi, publisher.publish, clock)
    except KeyboardInterrupt:
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
