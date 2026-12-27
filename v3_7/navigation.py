"""추종용 Nav2 목표. 지도에서 설 수 있는 점을 고른 뒤 주행 요청과 취소 결과를 관리한다."""
import math
import time

import cv2
import numpy as np
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data

UPDATE_PERIOD = 0.5   # 초
CAR_MOVEMENT = 0.20   # m


# ROS의 1차원 비용 목록을 행과 열로 복원한다. 이동 여유를 둔 free와 시야 검사에 쓰는 visible의 용도가 다르다.
# 처리 순서 · NavGoals.costmap_callback이 Costmap 생성 → NavGoals.update가 approaches에서 후보 선택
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

    # 지도 원점을 뺀 뒤 한 칸 크기(m)로 나눈다. 좌표는 x, y 순서지만 배열은 행(y), 열(x) 순서다.
    def clear(self, points, sight=False):
        points = np.asarray(points)
        if not np.isfinite(points).all():
            return False
        col, row = np.floor((points - self.origin) / self.res).astype(int).T
        h, w = self.free.shape
        if ((col < 0) | (row < 0) | (col >= w) | (row >= h)).any():
            return False
        return bool((self.visible if sight else self.free)[row, col].all())

    # 선분의 양 끝만 보면 중간 벽을 놓칠 수 있어 격자 반 칸 이하 간격으로 나눠 검사한다.
    def segment(self, a, b, sight=False):
        count = max(2, 1 + math.ceil(math.dist(a, b) / (self.res / 2)))
        return self.clear(np.linspace(a, b, count), sight)


# 차에서 로봇 쪽으로 반경만큼 떨어진 점부터 찾는다. 후보 위치로 향하는 각도에 π를 더해야 그 자리에서 차를 본다.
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

# RC카는 움직이므로 한 목표의 도착을 기다리는 동안에도 새 위치와 정지 요청을 받아야 한다.
# 수업의 단일 목표 전송을 확장해 목표 요청과 결과 확인을 서로 다른 제어 주기에 처리한다.
class NavGoals:
    """goToPose와 같은 액션을 비동기로 보낸다. 갱신 직전의 목표도 종료까지 추적한다."""

    def __init__(self, node):
        self.node = node
        self.client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        node.create_subscription(OccupancyGrid, 'global_costmap/costmap',
                                 self.costmap_callback, qos_profile_sensor_data)
        self.grid = None
        self.grid_time = -math.inf
        self.pending = None
        self.running = {}
        self.cancelling = False
        self.last_car = None
        self.sent = -math.inf
        self.radius = None

    # 전역 비용지도는 정지 후보를 고르는 데 쓴다. 후보까지 가는 경로와 속도는 Nav2가 계산한다.
    def costmap_callback(self, msg):
        try:
            self.grid = Costmap(msg)
            self.grid_time = time.monotonic() - self.node.age(msg.header)
        except ValueError as error:
            self.grid = None
            self.node.get_logger().warn(str(error), throttle_duration_sec=2.)

    def ready(self):
        return (self.grid is not None and time.monotonic() - self.grid_time < 2.5
                and self.client.server_is_ready())

    def busy(self):
        return self.pending is not None or bool(self.running)

    # 목표를 더 이상 쓸 수 없을 때 호출한다. 수락 대기 중인 요청도 있어서 취소 완료까지 여러 주기가 걸릴 수 있다.
    def reset(self):
        # 수락 대기 중 stop이 와도 수락 직후 취소한다.
        self.last_car = None
        self.cancelling = self.busy()
        if self.cancelling:
            self.cancel_handles()

    def cancel_handles(self):
        for sent, (handle, future, retry) in list(self.running.items()):
            if time.monotonic() >= retry:
                try:
                    handle.cancel_goal_async()
                except Exception as exc:
                    self.node.get_logger().error(f'Nav2 취소 전송 실패 · {exc}', throttle_duration_sec=1.)
                self.running[sent] = (handle, future, time.monotonic() + 1.)

    # pending은 서버의 수락 대기, running은 수락 뒤 최종 결과 대기다. 이전 목표의 늦은 결과와 최신 목표를 구분한다.
    def poll(self):
        # 취소 요청 응답만으로는 부족하다. 실제 액션 결과가 와야 탐색할 수 있다.
        if self.pending is not None and self.pending.done():
            handle = self.pending.result()
            self.pending = None
            if handle.accepted:
                self.running[self.sent] = (handle, handle.get_result_async(), 0.)
            elif not self.cancelling:
                return 'Nav2 목표 거절'
        for sent, (handle, future, _) in list(self.running.items()):
            if not future.done():
                continue
            status = future.result().status
            del self.running[sent]
            if not self.cancelling and sent == self.sent:
                if status != GoalStatus.STATUS_SUCCEEDED:
                    return f'Nav2 주행 실패 또는 취소 · 상태 {status}'
                self.node.get_logger().info('Nav2 접근 완료 · RC카 이동 대기')
        if self.cancelling:
            self.cancel_handles()
            self.cancelling = self.busy()
            if self.cancelling:
                self.node.get_logger().warn('Nav2 종료 확인 중 · 재탐색 보류', throttle_duration_sec=2.)
        elif self.pending is not None and time.monotonic() - self.sent > 2.:
            return 'Nav2 목표 수락 지연'
        return None

    # 연속 전송을 줄이기 위해 시간과 이동량을 함께 본다. 같은 반경이면 0.5초가 지나도 차가 0.20 m 미만 움직인 동안 기다린다.
    # approaches가 내놓은 첫 유효 지점을 사용한다. 후보가 없을 때는 기존 목표도 취소한다.
    def update(self, robot, car, radius):
        now = time.monotonic()
        if self.cancelling or self.pending is not None or now - self.sent < UPDATE_PERIOD:
            return
        if (self.last_car is not None and self.radius == radius
                and math.dist(car, self.last_car) < CAR_MOVEMENT):
            return
        # 차 주변의 빈 정지점만 선택한다. 경로와 속도는 외부 Nav2가 결정한다.
        candidate = next(approaches(self.grid, robot, car, radius), None)
        if candidate is None:
            self.reset()
            self.node.get_logger().warn('빈 접근점 없음 · 주행 보류', throttle_duration_sec=2.)
            return
        goal, yaw = candidate
        request = NavigateToPose.Goal()
        pose = request.pose
        pose.header.frame_id = 'map'
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = map(float, goal)
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        self.pending = self.client.send_goal_async(request)
        self.sent, self.last_car, self.radius = now, car.copy(), radius
        self.node.get_logger().info(f'Nav2 목표 ({goal[0]:.2f}, {goal[1]:.2f}) m')
