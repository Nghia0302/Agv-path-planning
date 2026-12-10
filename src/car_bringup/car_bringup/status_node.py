
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from geometry_msgs.msg import Point

class StatusNode(Node):
    def __init__(self):
        super().__init__('car_status')
        self.publisher = self.create_publisher(Int32, '/car', 10)
        self.number = 0
        self.timer = self.create_timer(1.0, self.publish_car)
        self.get_logger().info('Node has started')
        self.goal_subscription = self.create_subscription(Point, '/car/goal', self.goal_callback, 10)

    def goal_callback(self, msg):
        self.goal_x = msg.x  # Nhận và lưu tọa độ đích từ /car/goal để kiểm tra.
        self.goal_y = msg.y

        self.get_logger().info(f'Received goal: x={self.goal_x}, y={self.goal_y}')

    def publish_car(self):
        self.number += 1
        msg = Int32()
        msg.data = self.number
        self.publisher.publish(msg)
        self.get_logger().info(f'Sended: {msg.data}')   

def main(args=None):
    rclpy.init(args=args)
    node = StatusNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
