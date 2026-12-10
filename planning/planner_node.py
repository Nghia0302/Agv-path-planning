import math

import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from grid_practice import astar_path, inflate_obstacles, is_walkable, turn_waypoints


class PlannerNode(Node):
    def __init__(self):
        super().__init__("car_planner")
        self.clearance_m = self.declare_parameter("clearance_m", 0.20).value
        if not math.isfinite(self.clearance_m) or self.clearance_m < 0:
            raise ValueError("clearance_m phải là số hữu hạn, không âm")

        self.map_info = None
        self.map_signature = None
        self.grid = None
        self.goal_xy = None
        self.last_plan = None
        self.issue = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        latest_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.path_pub = self.create_publisher(Path, "/car/path", latest_qos)
        self.map_sub = self.create_subscription(OccupancyGrid, "/map", self.on_map, latest_qos)
        self.goal_sub = self.create_subscription(Point, "/car/goal", self.on_goal, 10)
        self.clicked_sub = self.create_subscription(
            PointStamped, "/clicked_point", self.on_clicked_point, 10
        )
        self.plan_timer = self.create_timer(0.5, self.plan_path)
        self.get_logger().info(f"Chờ /map, TF map → base_link và đích từ RViz (vùng đệm {self.clearance_m:.2f} m)")

    def on_map(self, msg):
        info = msg.info
        origin = info.origin
        rotation = origin.orientation
        valid = (
            msg.header.frame_id == "map"
            and info.width > 0 and info.height > 0
            and len(msg.data) == info.width * info.height
            and math.isfinite(info.resolution) and info.resolution > 0
            and math.isfinite(origin.position.x)
            and math.isfinite(origin.position.y)
            and all(math.isfinite(v) for v in (
                rotation.x, rotation.y, rotation.z, rotation.w
            ))
            and abs(rotation.x) < 1e-6
            and abs(rotation.y) < 1e-6
            and abs(rotation.z) < 1e-6
            and abs(abs(rotation.w) - 1.0) < 1e-6
            and all(-1 <= value <= 100 for value in msg.data)
        )
        if not valid:
            self.map_info = None
            self.map_signature = None
            self.grid = None
            self.last_plan = None
            self.report_issue("Bản đồ không hợp lệ: kiểm tra frame map, kích thước và gốc lưới")
            return

        signature = (info.width, info.height, info.resolution, origin.position.x,
                     origin.position.y, bytes(value + 1 for value in msg.data))
        if signature == self.map_signature:
            return

        # Quy ước dùng trong bài: -1 chưa biết, 0 trống, 100 có vật cản.
        # Chặn cả ô chưa biết và ô có giá trị từ 50 trở lên.
        grid = []
        for row in range(info.height):
            # ROS lưu hàng dưới trước; bài A* dùng hàng trên trước.
            offset = (info.height - 1 - row) * info.width
            values = msg.data[offset:offset + info.width]
            grid.append([1 if value < 0 or value >= 50 else 0 for value in values])  # Chặn cả ô chưa biết và ô có giá trị từ 50.

        self.map_info = info
        first_map = self.map_signature is None
        self.map_signature = signature
        self.grid = inflate_obstacles(grid, radius_cells=self.clearance_m / info.resolution)
        self.last_plan = None
        if first_map:
            self.get_logger().info(f"Đã nhận bản đồ {info.width}×{info.height}, {info.resolution:.2f} m/ô")
        self.plan_path()

    def world_to_cell(self, x, y):
        info = self.map_info
        col = (x - info.origin.position.x) / info.resolution
        row_from_bottom = (y - info.origin.position.y) / info.resolution
        if not (0 <= col < info.width and 0 <= row_from_bottom < info.height):
            return None
        return info.height - 1 - math.floor(row_from_bottom), math.floor(col)  # Đảo hàng vì lưới A* ở đây đếm từ trên xuống.

    def cell_to_world(self, row, col):
        info = self.map_info
        # +0.5 đưa tọa độ về tâm ô thay vì góc ô.
        x = info.origin.position.x + (col + 0.5) * info.resolution
        y = info.origin.position.y + (info.height - row - 0.5) * info.resolution  # Đổi ngược về tâm ô, dùng chiều y tính từ dưới.
        return x, y

    def new_path_message(self):
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        return msg

    def publish_empty_path(self):
        self.path_pub.publish(self.new_path_message())

    def report_issue(self, message):
        if message != self.issue:
            self.issue = message
            self.publish_empty_path()
            self.get_logger().warning(message)

    def on_clicked_point(self, msg):
        if msg.header.frame_id != "map":
            self.get_logger().warning("Đặt Fixed Frame = map trong RViz rồi chọn lại đích")
            return
        self.on_goal(msg.point)  # Sau khi kiểm tra frame map, dùng chung hàm nhận đích.

    def on_goal(self, msg):
        self.last_plan = None  # Đích mới buộc planner tính lại.
        self.issue = None
        if not (math.isfinite(msg.x) and math.isfinite(msg.y)):
            self.goal_xy = None
            self.report_issue("Tọa độ đích không hợp lệ")
            return

        self.goal_xy = (msg.x, msg.y)
        self.plan_path()

    def robot_position(self):
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", Time())  # Lấy vị trí thân xe trong frame map.
        except TransformException:
            return None
        age = self.get_clock().now() - Time.from_msg(tf.header.stamp)
        position = tf.transform.translation
        if age.nanoseconds > 1_000_000_000 or not (math.isfinite(position.x) and math.isfinite(position.y)):
            return None
        return position.x, position.y

    def plan_path(self):
        if self.goal_xy is None:
            return
        if self.grid is None:
            self.report_issue("Đã nhận đích. Đang chờ bản đồ /map")
            return

        start_xy = self.robot_position()
        if start_xy is None:
            self.last_plan = None
            self.report_issue("Đang chờ vị trí xe từ TF map → base_link")
            return

        start = self.world_to_cell(*start_xy)
        goal = self.world_to_cell(*self.goal_xy)
        cells_to_plan = (start, goal)
        if cells_to_plan == self.last_plan:
            return
        self.last_plan = cells_to_plan

        if goal is None or not is_walkable(self.grid, *goal):
            self.report_issue("Đích nằm ngoài vùng trống hoặc trong vùng đệm. Chọn điểm khác.")
            return
        if start is None or not is_walkable(self.grid, *start):
            self.report_issue("Vị trí xe nằm ngoài vùng trống hoặc trong vùng đệm. Kiểm tra map và TF.")
            return
        cells = astar_path(self.grid, start, goal, allow_diagonal=True)  # Planner ROS dùng A* tám hướng trên lưới có vùng đệm.
        if cells is None:
            self.report_issue("Không tìm thấy đường qua vùng trống tới đích")
            return

        points = [start_xy]  # Giữ tọa độ mét thật ở đầu và cuối tuyến.
        if start != goal:
            points.extend(self.cell_to_world(*cell) for cell in turn_waypoints(cells))
        points.append(self.goal_xy)
        path_msg = self.new_path_message()
        last_point = None
        for x, y in points:
            if last_point is not None and math.hypot(x - last_point[0], y - last_point[1]) < 1e-6:
                continue
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)
            last_point = (x, y)

        self.issue = None
        self.path_pub.publish(path_msg)
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))
        self.get_logger().info(f"/car/path: {length:.2f} m, {len(path_msg.poses)} điểm")


def main():
    rclpy.init()
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
