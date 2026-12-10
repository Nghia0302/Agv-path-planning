"""Phát bản đồ bài tập 7x7 lên /map để chạy planner trên laptop."""

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class SampleMapNode(Node):
    def __init__(self):
        super().__init__("sample_map")
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.map_pub = self.create_publisher(OccupancyGrid, "/map", map_qos)

        msg = OccupancyGrid()  # Bản đồ mẫu 7×7, mỗi ô rộng 0.2 m.
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.map_load_time = msg.header.stamp
        msg.info.width = 7
        msg.info.height = 7
        msg.info.resolution = 0.2
        # Góc dưới trái. Tâm ô (hàng 3, cột 0) tương ứng (0, 0) mét.
        msg.info.origin.position.x = -0.1
        msg.info.origin.position.y = -0.7
        msg.info.origin.orientation.w = 1.0
        msg.data = [0] * 49
        # ROS lưu data theo chỉ số: hàng tính từ dưới * chiều rộng + cột.
        msg.data[3 * 7 + 3] = 100

        self.map_pub.publish(msg)  # QoS giữ mẫu cuối khi node còn sống.
        self.get_logger().info("Da phat map 7x7, vat can o giua, 0.20 m/o")


def main():
    rclpy.init()
    node = SampleMapNode()
    try:
        # Giữ node sống để gửi bản đồ đã lưu cho planner mở sau.
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
