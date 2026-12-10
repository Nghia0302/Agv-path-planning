"""Tiếp nhận map và lập tuyến xem trước trong luồng nền."""

from concurrent.futures import CancelledError, Future
from dataclasses import dataclass
import math
from threading import Event
from time import monotonic

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RosPath

from .planner.grid import MapGrid
from .settings import (
    BRAKE_LEAD_M,
    START_DRIFT_M,
)


@dataclass
class PendingPlan:
    grid: MapGrid
    goal: tuple
    future: Future
    cancel: Event


class RoutePreview:
    def on_map(self, message):
        info = message.info
        p, q = info.origin.position, info.origin.orientation
        key = (message.header.frame_id, info.width, info.height, info.resolution, p.x, p.y,
               q.x, q.y, q.z, q.w, message.data.tobytes())
        if key == self.map_key:
            return
        self.map_key = key
        self.cancel_plan('Map vừa thay đổi. Bấm Xem tuyến để tính lại.')
        try:
            self.grid = MapGrid(message)
        except ValueError as exc:
            self.grid = None
            self.draw_map(None)
            self.abort(str(exc))
            self.publish_route([])
            return
        self.draw_map(self.grid)
        if self.recovery is not None:
            self.abort('Map đổi trong lúc replan. Đã dừng AUTO.')
            return
        if self.route:
            remaining = (self.route if self.token is None else
                         self.route[self.segment - 1:])
            heading = (self.target_heading if self.token is not None
                       else self.pose[2] if self.pose else None)
            if not (self.grid.path_clear(remaining, heading) and self.grid.has_route_clearance(remaining)):
                self.abort('Map vừa thay đổi và tuyến bị chặn. Hãy xem lại tuyến.')  # Dừng nếu map mới chắn phần tuyến còn lại.
                self.publish_route([])

    def publish_route(self, route):
        if not route:
            self.preview_wait_until = None
            self.cancel_plan()
        self.route = route
        path = RosPath()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y in route:
            point = PoseStamped()
            point.header = path.header
            point.pose.position.x, point.pose.position.y = x, y
            point.pose.orientation.w = 1.0
            path.poses.append(point)
        self.path_pub.publish(path)  # Phát tuyến để RViz xem cùng tuyến Qt vẽ.
        self.draw_route(route)

    def plan(self, goal):
        if self.token is not None:
            raise ValueError('Đợi phiên AUTO kết thúc trước khi xem tuyến mới.')
        self.publish_route([])
        self.pending_plan = self.submit_plan(goal)
        self.report('Đang tính tuyến…')

    def submit_plan(self, goal):
        if self.grid is None:
            raise ValueError('Chưa nhận /map từ SLAM Toolbox.')
        if self.pose is None:
            raise ValueError('Chưa nhận TF map → base_link. Kiểm tra SLAM và odometry.')
        # Chỉ tính tuyến trên worker. Qt, DDS và MQTT tiếp tục chạy trên luồng cũ.
        grid, pose = self.grid, self.pose
        cancel = Event()
        future = self.plan_executor.submit(grid.plan_auto, pose[:2], goal, pose[2], cancelled=cancel.is_set)
        return PendingPlan(grid, goal, future, cancel)

    def cancel_plan(self, reason=None):
        request = self.pending_plan
        if request is None:
            return
        self.pending_plan = None
        request.cancel.set()
        request.future.cancel()
        if reason:
            self.report(reason)

    def poll_plan(self):
        request = self.pending_plan
        if request is None or self.pose is None or not request.future.done():
            return
        self.pending_plan = None
        grid = request.grid
        try:
            plan = request.future.result()
            if grid is not self.grid:
                raise ValueError('Map đã thay đổi. Bấm Xem tuyến để tính lại.')
            route = self.validate_preview(plan.points)
        except CancelledError:
            self.report('Đã hủy tính tuyến.')
            return
        except ValueError as exc:
            if self.draw_plan_error is None:
                self.report(str(exc))
            else:
                self.draw_plan_error(request.goal, exc)
            return
        except Exception as exc:
            self.get_logger().error(f'Lỗi tính tuyến: {exc}')
            self.report('Có lỗi khi tính tuyến. Hãy bấm Xem tuyến lại.')
            return
        self.publish_route(route)
        if len(route) == 1:
            self.report('Xe đang ở gần điểm đích.')
            return
        length = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
        gaps = (grid.segment_clearance(*route[:2]), *plan.clearances[1:])
        detail = ', '.join(f'{gap*100:.1f}' for gap in gaps)
        summary = (f'Tuyến {length:.2f} m · Hở từng đoạn {detail} cm · '
                   f'{plan.searches} lượt A* · {plan.elapsed_ms:.0f} ms')
        self.get_logger().info(summary)
        self.report(summary)

    def validate_preview(self, route):
        if not route:
            raise ValueError('Không tìm được tuyến hợp lệ.')
        pose = self.pose
        if pose is None:
            raise ValueError('Chưa có định vị mới để kiểm tra tuyến.')
        limit = START_DRIFT_M if len(route) >= 2 else BRAKE_LEAD_M
        if math.dist(pose[:2], route[0]) > limit:
            raise ValueError('Xe đã dịch chuyển. Bấm Xem tuyến để tính lại.')
        if len(route) >= 2:
            route = [pose[:2], *route[1:]]
            if (math.dist(*route[:2]) < BRAKE_LEAD_M or not self.grid.path_clear(route, pose[2])
                    or not self.grid.has_route_clearance(route)):
                raise ValueError('Tuyến chưa đủ khoảng hở ở pose mới. Bấm Xem tuyến để tính lại.')
        return route

    def restore_preview(self):
        deadline = self.preview_wait_until
        if deadline is None:
            return
        self.preview_wait_until = None
        if monotonic() >= deadline:
            self.publish_route([])
            self.report('Đã hết thời gian chờ định vị. Bấm Xem tuyến để tính lại.')
        elif self.route:
            try:
                route = self.validate_preview(self.route)
            except ValueError as exc:
                self.publish_route([])
                self.report(str(exc))
            else:
                self.publish_route(route)
                self.report('Định vị đã trở lại. Tuyến đã được kiểm tra lại.')
        elif self.pending_plan is not None:
            self.report('Định vị đã trở lại. Đang kiểm tra tuyến…')
