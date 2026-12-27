"""V3.2 · Nav2에 우회 경로만 요청한다. 이 모듈은 이동 액션이나 속도를 보내지 않는다."""
import math
import time

from action_msgs.msg import GoalStatus
import cv2
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid, Path
import numpy as np
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data

REPLAN_S = 0.55
PATH_TTL_S = 1.3
CAR_SHIFT_M = 0.35
LOOKAHEAD_M = 0.35


class Costmap:
    """Nav2의 map 기준 전역 비용지도. 미확인 영역과 벽은 통과 금지."""

    def __init__(self, msg):
        info = msg.info
        self.res = info.resolution
        origin = info.origin
        q = origin.orientation
        self.origin = np.array([origin.position.x, origin.position.y])
        if (msg.header.frame_id != 'map' or not 0 < self.res <= 0.2
                or not np.isfinite(self.origin).all() or not 0.99999 <= abs(q.w) <= 1.00001
                or not math.hypot(q.x, q.y, q.z) <= 0.00001
                or not info.width or not info.height):
            raise ValueError('map 프레임, 해상도 또는 원점 확인 필요')
        data = np.asarray(msg.data).reshape(info.height, info.width)
        # 99는 차체가 장애물에 닿을 수 있는 셀, 100은 장애물이다.
        # 비용지도의 팽창에 더해 지도 경계와 미확인 셀에도 차체 여유를 둔다.
        known = (data >= 0) & (data < 100)
        dist = cv2.distanceTransform(np.pad(known.astype('uint8'), 1), cv2.DIST_L2, 5)
        self.free = (dist[1:-1, 1:-1] * self.res >= 0.22) & (data < 99)
        self.visible = known

    def clear(self, points, sight=False):
        points = np.asarray(points)
        if not np.isfinite(points).all():
            return False
        col, row = np.floor((points - self.origin) / self.res).astype(int).T
        h, w = self.free.shape
        if ((col < 0) | (row < 0) | (col >= w) | (row >= h)).any():
            return False
        return bool((self.visible if sight else self.free)[row, col].all())

    def segment(self, a, b, sight=False):
        count = max(2, 1 + math.ceil(math.dist(a, b) / (self.res / 2)))
        return self.clear(np.linspace(a, b, count), sight)


def approaches(grid, robot, car, radius):
    # 직선 방향의 정지점이 벽이면 차 주변에서 좌우로 각도를 바꿔 고른다.
    theta = math.atan2(robot[1] - car[1], robot[0] - car[0])
    for offset in (0, 25, -25, 50, -50, 75, -75, 100, -100):
        yaw = theta + math.radians(offset)
        ray = np.array([math.cos(yaw), math.sin(yaw)])
        goal = car + radius * ray
        # 차 자체가 라이다에 잡힐 수 있으므로 시야 검사에서 차 근처 20cm는 뺀다.
        if grid.clear([goal]) and grid.segment(goal, car + 0.2 * ray, sight=True):
            yield goal, yaw + math.pi


def checked_points(path, grid, robot, car, goal, radius):
    """경로점 사이도 검사한다. NavFn이 목표 대신 반환한 먼 대체 지점은 거부한다."""
    if path.header.frame_id != 'map' or not path.poses:
        return None
    points = np.array([(p.pose.position.x, p.pose.position.y) for p in path.poses])
    if (not grid.clear(points) or math.dist(points[-1], goal) > 0.12
            or math.dist(points[0], robot) > 0.40):
        return None
    # 긴 구간은 반 셀 간격으로 보간해 얇은 벽이나 차량을 건너뛰지 않도록 한다.
    lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
    s = np.r_[0., np.cumsum(lengths)]
    steps = np.linspace(0, s[-1], max(2, 1 + math.ceil(s[-1] * 2 / grid.res)))
    route = np.column_stack([np.interp(steps, s, axis) for axis in points.T])
    if not grid.clear(route) or np.min(np.linalg.norm(route - car, axis=1)) < radius - 0.12:
        return None
    return route


def waypoint(grid, route, robot, car, radius):
    """경로를 따라 조금 앞을 본다. 곡선에서 벽을 가로질러 지름길로 가지 않는다."""
    distances = np.linalg.norm(route - robot, axis=1)
    nearest = int(np.argmin(distances))
    if distances[nearest] > 0.25 or not grid.clear(route[nearest:]):
        return None
    if np.min(np.linalg.norm(route[nearest:] - car, axis=1)) < radius - 0.12:
        return None
    # 가까운 점부터 순서대로 검사해 벽 반대편의 경로점으로 점프하지 않는다.
    point = None
    for i in range(nearest, len(route)):
        if not grid.segment(robot, route[i]):
            break
        if distances[i] >= 0.04:
            point = route[i]
        if distances[i] >= LOOKAHEAD_M:
            break
    return point


class RoutePlanner:
    def __init__(self, node):
        self.node = node
        self.client = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
        self.pub = node.create_publisher(Path, 'follow_path_preview', 1)
        node.create_subscription(OccupancyGrid, 'global_costmap/costmap',
                                 self.costmap_callback, qos_profile_sensor_data)
        self.grid = None
        self.grid_time = -math.inf
        self.pending = None
        self.reset()

    def costmap_callback(self, msg):
        try:
            self.grid = Costmap(msg)
            stamp = msg.header.stamp
            age = self.node.get_clock().now().nanoseconds / 1e9 - stamp.sec - stamp.nanosec / 1e9
            self.grid_time = time.monotonic() - abs(age)
        except ValueError as error:
            self.grid = None
            self.node.get_logger().warn(str(error), throttle_duration_sec=2.0)

    def ready(self):
        return (self.grid is not None and time.monotonic() - self.grid_time < 2.5
                and self.client.server_is_ready())

    def reset(self):
        # 요청을 무효화한다. 늦게 도착한 계산 결과는 다음 탐색에서 절대 사용하지 않는다.
        self.pending = self.route = None
        self.next_plan = 0.0
        self.choice = 0

    def request(self, now, robot, car, radius):
        self.next_plan = now + REPLAN_S
        options = list(approaches(self.grid, robot, car, radius))
        if not options:
            self.route = None
            return
        goal, yaw = options[self.choice % len(options)]
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = map(float, goal)
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        # 액션 응답을 기다리며 제어·정지 콜백을 막지 않는다.
        request = ComputePathToPose.Goal(goal=pose, use_start=False)
        self.pending = self.client.send_goal_async(request)
        self.waiting_accept = True
        self.requested = (now, car, radius, goal)

    def poll(self, now, robot, car, radius):
        sent, previous, distance, goal = self.requested
        if now - sent > PATH_TTL_S or math.dist(previous, car) > CAR_SHIFT_M or distance != radius:
            self.reset()
            return
        if not self.pending.done():
            return
        response = self.pending.result()
        if self.waiting_accept and response.accepted:
            self.pending = response.get_result_async()
            self.waiting_accept = False
            return
        self.pending = None
        self.route = None
        if (not self.waiting_accept and response.status == GoalStatus.STATUS_SUCCEEDED
                and response.result.error_code == 0):
            path = response.result.path
            points = checked_points(path, self.grid, robot, car, goal, radius)
            if points is not None:
                self.route = (sent, previous, radius, points)
                self.pub.publish(path)
                self.choice = 0
                return
        # 경로 거절·실패 시 다음 후보를 검사한다. 직접 전진으로 대체하지 않는다.
        self.choice += 1
        self.node.get_logger().warn('경로 없음 또는 검증 실패 · 정지 후 다른 접근점 확인',
                                    throttle_duration_sec=2.0)

    def next_point(self, robot, car, radius):
        now = time.monotonic()
        if not self.ready():
            self.reset()
            return None
        if self.pending is not None:
            self.poll(now, robot, car, radius)
        if self.pending is None and now >= self.next_plan:
            self.request(now, robot, car, radius)
        if self.route is None:
            return None
        sent, old_car, old_radius, points = self.route
        if now - sent > PATH_TTL_S or math.dist(old_car, car) > CAR_SHIFT_M or old_radius != radius:
            self.route = None
            return None
        return waypoint(self.grid, points, robot, car, radius)
