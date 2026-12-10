import json
import math

import paho.mqtt.client as mqtt
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point

class MqttBridge(Node):
    def __init__(self):
        super().__init__('mqtt_bridge')
        self.goal_publisher = self.create_publisher(Point, '/car/goal', 10)

        if hasattr(mqtt, 'CallbackAPIVersion'):
            self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
            client_id='car_ros_bridge')
        else:
            self.client = mqtt.Client(client_id='car_ros_bridge')
        
        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message
        self.client.connect('127.0.0.1', 1883, 60)
        self.client.loop_start()

    def on_connect(self, client, userdata, flags, reason_code, propertirs=None):
        if reason_code == 0:
            client.subscribe('car/goal')  # Nhánh demo nhận đích MQTT, tách khỏi AUTO trên Qt.
            self.get_logger().info('Connected')
        else:
            self.get_logger().error(f'Connection refused: {reason_code}')

    def on_message(self, client, user, message):
        try:
            data = json.loads(message.payload.decode('utf-8'))
            x = data['x']
            y = data['y']

            for value in (x,y):
                if type(value) not in (int, float):
                    raise ValueError('x, y is a number')
                if not math.isfinite(value):
                    raise ValueError('x, y is limit')

            goal = Point()
            goal.x = float(x)
            goal.y = float(y)
            goal.z = 0.0

            self.goal_publisher.publish(goal)  # JSON hợp lệ đã được đổi thành ROS Point.
            self.get_logger().info(f'MQTT -> ROS2: x = {goal.x}, y = {goal.y} ')
        
        except (ValueError, KeyError, TypeError,OverflowError) as error:
            self.get_logger().warning(f'data is not valid: {error}')

def main(args = None):
        rclpy.init(args=args)
        node = None

        try:
            node = MqttBridge()
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            if node is not None:
                node.client.disconnect()
                node.client.loop_stop()
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()

if __name__ == '__main__':
    main()    