"""자동 접근 노드. run에서 준비 → 언도킹 → 접근 → 추종 인계 순서로 읽는다."""

import math
import sys
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import TaskResult
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from turtlebot4_navigation.turtlebot4_navigator import TurtleBot4Navigator
from visualization_msgs.msg import Marker, MarkerArray
from sensor_msgs.msg import CompressedImage, LaserScan


# 차 위치는 최초 측정값이다. 이동한 차를 추적하지 않는다.
MIN_STANDOFF = 0.30
GOAL_CLEARANCE = 0.25
DISTANCE_TOLERANCE = 0.03


# 목표 반경과 경로가 차에 접근할 수 있는 최소 거리를 구별한다. 반경 0.30 m에서는 하한이 0.27 m다.
def minimum_distance(standoff):
    """짧은 접근은 목표 안쪽 3 cm까지 허용하고 기존 55 cm 제한을 상한으로 둔다."""
    return min(0.55, standoff - DISTANCE_TOLERANCE)


# 도착 판정 뒤에도 목표보다 멀 수 있다. 추가 직진을 허용할 거리, 방향, 지도 여유를 차례로 검사한다.
def final_advance(grid, xy, yaw, target, standoff):
    """차를 향하고 전방이 빈 경우에만 남은 거리만큼 직진한다."""
    remaining = math.dist(xy, target) - standoff
    if remaining <= DISTANCE_TOLERANCE + 1e-9:
        return 0.0
    if remaining > 0.25 + 1e-9:
        raise RuntimeError('남은 거리가 25 cm를 초과하여 추가 전진하지 않습니다.')
    remaining = min(remaining, 0.25)
    bearing = math.atan2(target[1] - xy[1], target[0] - xy[0])
    if not math.isfinite(yaw) or math.cos(bearing - yaw) < math.cos(math.radians(15)):
        raise RuntimeError('RC카 방향과 15° 넘게 어긋나 추가 전진하지 않습니다.')
    steps = math.ceil(remaining / (grid.info.resolution / 2))
    for i in range(steps + 1):
        d = remaining * i / steps
        point = (xy[0] + d * math.cos(yaw), xy[1] + d * math.sin(yaw))
        if not free(grid, point, GOAL_CLEARANCE):
            raise RuntimeError('직진 구간의 지도 여유 공간이 부족합니다.')
    return remaining


# 마커의 여러 도형 중 RC카 위치를 나타내는 정보를 골라 평면 좌표로 읽는다.
# webcam의 id 1만 읽는다. fixed_dummy 마커는 접근 목표에서 제외된다.
def car_position(msg):
    """문자열 마커가 아닌 빨간 구의 좌표만 읽는다."""
    for marker in msg.markers:
        if marker.ns == 'webcam' and marker.id == 1:
            p = marker.pose.position
            if (marker.action == Marker.ADD and marker.type == Marker.SPHERE
                    and marker.header.frame_id == 'map' and math.isfinite(p.x)
                    and math.isfinite(p.y)):
                return (p.x, p.y)
    return None


# 같은 좌표가 두 지도에서 같은 바닥 위치를 가리켜야 웹캠 좌표로 길을 찾을 수 있다.
def same_map(grid, preview):
    """보정 지도와 Nav2 지도의 원점, 해상도, 점유 셀을 대조한다."""
    a, b = grid.info, preview.info
    return (grid.header.frame_id == preview.header.frame_id == 'map'
            and (a.width, a.height, a.origin) == (b.width, b.height, b.origin)
            and math.isclose(a.resolution, b.resolution, rel_tol=1e-6) and a.resolution > 0
            and a.origin.orientation.w == 1.0
            and len(grid.data) == a.width * a.height and grid.data == preview.data)


# 지도 좌표(m)를 셀 번호로 바꾼다. 여유 거리를 요청하면 주변까지 비어 있어야 후보로 쓸 수 있다.
def free(grid, xy, radius=0.0):
    # turtlebot_map2의 원점 회전은 0이다. 미확인 셀과 지도 밖도 제외한다.
    info = grid.info
    col = math.floor((xy[0] - info.origin.position.x) / info.resolution)
    row = math.floor((xy[1] - info.origin.position.y) / info.resolution)
    n = math.ceil(radius / info.resolution)
    for j in range(row - n, row + n + 1):
        for i in range(col - n, col + n + 1):
            if (not 0 <= i < info.width or not 0 <= j < info.height
                    or grid.data[j * info.width + i] != 0):
                return False
    return True


# 차를 중심으로 원을 그린다고 생각하자. 로봇 쪽부터 15도씩 좌우로 돌며 정지 후보를 찾는다.
# yield는 후보 하나를 돌려준다. 호출자가 그 후보를 거부하면 다음 후보부터 계산을 이어 간다.
def approach_points(grid, robot, car, standoff):
    """로봇 쪽부터 차 주변을 탐색한다. 벽 너머의 목표는 제외한다."""
    bearing = math.atan2(robot[1] - car[1], robot[0] - car[0])
    count = math.ceil(standoff / (grid.info.resolution / 2))
    for offset in range(0, 181, 15):
        for angle in ([offset] if offset in (0, 180) else [offset, -offset]):
            theta = bearing + math.radians(angle)
            dx, dy = standoff * math.cos(theta), standoff * math.sin(theta)
            goal = (car[0] + dx, car[1] + dy)
            if not free(grid, goal, GOAL_CLEARANCE):
                continue
            if all(free(grid, (car[0] + dx*i/count, car[1] + dy*i/count))
                   for i in range(count + 1)):
                yield goal, math.degrees(math.atan2(-dy, -dx))


# 경로의 두 끝점이 안전해도 그 사이 선분이 차를 가로지를 수 있다.
def valid_path(path, grid, car, goal, standoff):
    """계획 경로가 차를 가로지르거나 목표에서 멀리 끝나면 거부한다."""
    if not path or not path.poses or path.header.frame_id != 'map':
        return False
    limit = minimum_distance(standoff)
    previous = None
    for pose in path.poses:
        p = pose.pose.position
        point = (p.x, p.y)
        if not all(map(math.isfinite, point)) or not free(grid, point):
            return False
        if previous is not None:
            x, y = previous
            dx, dy = p.x - x, p.y - y
            length_sq = dx*dx + dy*dy
            # 차에서 선분까지 가장 가까운 점을 구한다. t=0은 시작점, t=1은 끝점이다.
            # 수선의 발이 선분 밖에 있으면 가까운 끝점까지의 거리를 쓴다.
            if length_sq:
                t = ((car[0]-x)*dx + (car[1]-y)*dy) / length_sq
                t = max(0.0, min(1.0, t))
                if math.dist((x + t*dx, y + t*dy), car) < limit:
                    return False
        if math.dist(point, car) < limit:
            return False
        previous = point
    return math.dist(previous, goal) <= min(0.10, standoff - limit)


# 수업 day3/3_1_a_nav_to_pose.py처럼 TurtleBot4Navigator를 쓴다. 여기서는 목표를 웹캠 좌표로부터 생성한다.
class AutoNavigator(TurtleBot4Navigator):
    def __init__(self):
        super().__init__()
        self.standoff = float(self.declare_parameter('standoff', MIN_STANDOFF).value)
        self.target = self.latest = None
        self.last_seen = -math.inf
        self.grid = self.preview = None
        self.tf_buffer = Buffer()
        self.tf_error = ''
        self.robot_yaw = math.nan
        self.adjusting = False
        self.auto_follow = self.declare_parameter('auto_follow', False).value
        # 두 모드 중 하나를 명시해야 한다. 이 파일만 실수로 실행해도 자동 출발하지 않는다.
        self.approach_only = self.declare_parameter('approach_only', False).value
        self.follow_status = ''
        self.follow_ready_time = -math.inf
        self.stop_requested = False
        self.transferred = False
        self.status_time = self.image_time = self.scan_time = -math.inf
        # 접근만 할 때도 stop을 받아야 한다. 인계 서비스와 처리 영상은 auto/full에만 필요하다.
        self.create_subscription(String, 'follow_event', self.follow_event_callback, 10)
        if self.approach_only:
            self.create_subscription(LaserScan, 'scan', self.scan_callback, qos_profile_sensor_data)
        if self.auto_follow:
            self.create_subscription(String, 'follow_status', self.follow_status_callback, 1)
            self.stop_pub = self.create_publisher(String, 'follow_event', 1)
            self.takeover = self.create_client(Trigger, 'follow_takeover')
        self.listener = TransformListener(self.tf_buffer, self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'map', self.map_callback, qos)
        self.create_subscription(OccupancyGrid, 'webcam_map', self.preview_callback, qos)
        self.create_subscription(MarkerArray, 'webcam_markers', self.marker_callback, 1)

    def map_callback(self, msg):
        self.grid = msg

    def preview_callback(self, msg):
        self.preview = msg

    # 마커를 받을 때마다 최신 위치를 저장한다. 실제 출발 여부는 아래 run에서 별도로 판단한다.
    def marker_callback(self, msg):
        self.latest = car_position(msg)
        self.last_seen = time.monotonic()

    def follow_status_callback(self, msg):
        self.status_time = time.monotonic()
        self.follow_status = msg.data
        if msg.data in ('ready', 'detected'):
            self.follow_ready_time = time.monotonic()
        elif msg.data == 'stopped':
            self.stop_requested = True

    def follow_event_callback(self, msg):
        if msg.data.strip().lower() == 'stop':
            self.stop_requested = True

    # ROS 시각으로 메시지가 얼마나 오래됐는지 구한 뒤 대기시간 계산에 쓰는 단조 시계로 옮긴다.
    def capture_time(self, msg):
        delta = self.get_clock().now() - Time.from_msg(msg.header.stamp)
        return time.monotonic() - abs(delta.nanoseconds) / 1e9

    def image_callback(self, msg):
        if msg.data:
            self.image_time = self.capture_time(msg)

    def scan_callback(self, msg):
        valid = any(math.isfinite(r) and msg.range_min <= r <= msg.range_max
                    for r in msg.ranges)
        self.scan_time = self.capture_time(msg) if valid else -math.inf

    def scan_ready(self):
        # 유효한 거리값이 포함된 스캔을 최근 1초 안에 받았는지 확인한다.
        return time.monotonic() - self.scan_time < 1.

    # 도킹 중에는 waiting이 정상일 수 있다. 언도킹 전에 실제 처리 영상과 유효한 scan까지 들어오는지 본다.
    # 원본 RGB를 받더라도 깊이 복원이나 동기화가 실패하면 처리 영상은 없을 수 있다.
    def dock_sensors_ready(self):
        # 도킹 중 handoff의 정상 상태는 waiting이다. ready는 언도킹 뒤에 확인한다.
        now = time.monotonic()
        if self.approach_only:
            return self.scan_ready()
        return (self.follow_status == 'waiting' and now - self.status_time < 1.
                and self.takeover.service_is_ready()
                and now - self.image_time < 0.4 and now - self.scan_time < 1.)

    def check_stop(self):
        if self.stop_requested:
            raise RuntimeError('중지 요청으로 작업을 종료합니다.')

    # 이전에 받은 상태 하나로 출발하지 않도록 이번 대기 시작 이후의 응답을 기다린다.
    def wait_for_motion_ready(self):
        # approach는 추종 노드를 띄우지 않는다. 접근 노드가 직접 최신 scan을 확인한다.
        if self.approach_only:
            self.wait_for(self.scan_ready, '접근 전 유효한 scan 미수신', 8)
            self.check_stop()
            return
        since = time.monotonic()
        self.wait_for(lambda: self.follow_status in ('ready', 'detected')
                      and self.follow_ready_time >= since and self.takeover.service_is_ready(),
                      'follower의 stage:=handoff, 카메라, 라이다 상태를 확인하세요.', 8)
        self.check_stop()

    def detected(self):
        return (self.auto_follow and self.follow_status == 'detected'
                and time.monotonic() - self.follow_ready_time < 0.4)

    # follow_status는 관측 상태를 알리는 토픽이다. 실제 제어권을 넘길 때는 응답을 받는 Trigger 서비스를 쓴다.
    def start_follow(self):
        # 서비스가 실제로 시작을 승인했는지 확인한다. 응답이 유실되면 정지 요청한다.
        self.check_stop()
        if self.is_docked is not False or not self.takeover.service_is_ready():
            raise RuntimeError('추종 노드 또는 언도킹 상태 확인 실패')
        try:
            future = self.takeover.call_async(Trigger.Request())
            self.wait_for(future.done, '추종 전환 응답 시간 초과', 2)
            self.check_stop()
            reply = future.result()
            if not reply.success:
                raise RuntimeError(reply.message)
            self.transferred = True
            self.info(f'{reply.message} · 이후 정지는 follow_event stop 또는 추종 창에서 Q')
        finally:
            if not self.transferred:
                self.stop_pub.publish(String(data='stop'))

    # 주행 액션은 실행 중 취소할 수 있다. 취소 요청 접수와 실제 종료 사이에 추종을 시작하면 두 목표가 겹친다.
    def monitor_motion(self):
        """현재 접근 또는 마지막 직진 액션이 종료된 뒤에만 속도 제어권을 넘긴다."""
        started = time.monotonic()
        while not self.isTaskComplete():
            self.check_stop()
            if self.approach_only and not self.scan_ready():
                raise RuntimeError('접근 중 scan 지연 또는 유효값 없음')
            if self.auto_follow and (self.follow_status == 'active'
                                     or time.monotonic() - self.follow_ready_time > 2.0):
                raise RuntimeError('추종 대기 상태를 확인할 수 없어 주행을 취소합니다.')
            if time.monotonic() - started > 600:
                raise RuntimeError('접근 주행 시간 초과')
            if not self.detected():
                continue
            self.info('OAK-D RC카 연속 감지 · 현재 Nav2 액션 취소 요청')
            self.goal_handle.cancel_goal_async()
            # 취소 요청 접수만으로는 컨트롤러가 정지한 것이 아니다.
            self.wait_for(self.result_future.done, 'Nav2 종료 미확인 · 추종 전환 금지', 5)
            self.status = self.result_future.result().status
            if self.status not in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_SUCCEEDED):
                raise RuntimeError('Nav2 비정상 종료 · 추종 전환 금지')
            self.info('Nav2 액션 종료 확인')
            self.start_follow()
            return True
        self.check_stop()
        if self.getResult() != TaskResult.SUCCEEDED:
            raise RuntimeError('접근 주행이 중단되었습니다.')
        if self.approach_only:
            # 인계 대기 3초를 생략한다. 호출자가 남은 거리와 저속 보정 여부를 확인한다.
            return False
        if self.detected():
            self.start_follow()
            return True

        # 정지 상태에서 최대 3초 더 본다. 접근 중 취소와 달리 여기서는 이미 주행이 끝났다.
        self.info('접근 구간 완료 · 정지 상태에서 최대 3초간 OAK-D 재확인')
        end = time.monotonic() + 3.
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            self.check_stop()
            if self.detected():
                self.start_follow()
                return True
        self.wait_for_motion_ready()
        if self.detected():
            self.start_follow()
            return True
        return False

    # map에서 본 로봇 기준점의 위치와 방향을 얻는다. 웹캠 고정점도 map이므로 두 위치를 직접 비교할 수 있다.
    def robot_position(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException as error:
            self.tf_error = str(error)
            return None
        age = (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds / 1e9
        p = tf.transform.translation
        max_age = 0.3 if self.adjusting else 1.5
        if abs(age) > max_age:
            self.tf_error = f'현재 시각과 TF 시각 차이 {age:.2f}초 (허용 ±{max_age}초)'
            return None
        if not math.isfinite(p.x) or not math.isfinite(p.y):
            self.tf_error = '위치 좌표가 유효하지 않습니다.'
            return None
        q = tf.transform.rotation
        self.robot_yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        return (p.x, p.y)

    def wait_for_position(self, timeout=5):
        # Nav2 준비 대기 중 밀린 TF 콜백을 처리한다. 주행 중에는 기다리지 않는다.
        end = time.monotonic() + timeout
        while (xy := self.robot_position()) is None:
            self.check_stop()
            if time.monotonic() >= end:
                raise RuntimeError(f'map → base_link TF 확인 실패 · {self.tf_error}')
            rclpy.spin_once(self, timeout_sec=0.1)
        return xy

    def wait_for(self, condition, message, timeout=12):
        end = time.monotonic() + timeout
        while not condition():
            self.check_stop()
            if time.monotonic() >= end:
                raise RuntimeError(message)
            rclpy.spin_once(self, timeout_sec=0.1)

    # 웹캠의 고정점 메시지를 재검사한다. 실제 차가 그 자리에서 움직였는지 새로 촬영하는 과정은 아니다.
    def check_target(self):
        # 입력 대기 중 쌓인 예전 값 대신 새로 도착한 마커를 확인한다.
        now = time.monotonic()
        self.wait_for(lambda: self.last_seen >= now, '웹캠 마커 수신 실패', 4)
        if self.latest != self.target or not same_map(self.grid, self.preview):
            raise RuntimeError('RC카 위치 또는 지도가 변경되었습니다. 다시 시작하세요.')

    # 임시 구독으로 출발 직전의 센서를 검사한다. finally는 검사 중 예외가 발생해도 구독을 정리한다.
    def undock(self):
        # 시작 직전 새 도킹 상태를 받고, 언도킹 중에도 stop을 처리한다.
        # auto/full은 언도킹 직전에만 두 센서를 직접 구독한다. approach는 기존 scan 구독을 유지한다.
        temporary = []
        if self.auto_follow:
            temporary.append(self.create_subscription(
                CompressedImage, 'follow_detection/compressed', self.image_callback, qos_profile_sensor_data))
            temporary.append(self.create_subscription(
                LaserScan, 'scan', self.scan_callback, qos_profile_sensor_data))
        try:
            self.is_docked = None
            self.wait_for(lambda: self.is_docked is not None, '도킹 상태 재확인 실패', 3)
            self.wait_for(self.dock_sensors_ready, '언도킹 전 센서 또는 인계 준비 확인 실패', 15)
            self.check_target()
            self.wait_for_position()
            self.wait_for(self.dock_sensors_ready, '언도킹 직전 센서 지연', 2)
            self.check_stop()
            if self.is_docked is not True or self.latest != self.target:
                raise RuntimeError('도킹 상태 또는 웹캠 목표 변경')
        finally:
            for subscription in temporary:
                self.destroy_subscription(subscription)
        self.info('자동 언도킹 시작')
        self.undock_send_goal()
        self.check_stop()
        if self.undock_result_future is None:
            raise RuntimeError('언도킹 요청 거절')

        def undocked():
            if self.approach_only and not self.scan_ready():
                raise RuntimeError('언도킹 중 scan 지연 또는 유효값 없음')
            return self.undock_result_future.done()

        self.wait_for(undocked, '언도킹 시간 초과', 30)
        self.undock_status = self.undock_result_future.result().status
        self.check_stop()

    # 후보를 만들고 Nav2에 경로를 물어본 뒤 검사에 통과하는 첫 목표를 고른다. getPath 단계에서는 이동하지 않는다.
    def plan(self):
        robot = self.wait_for_position()
        if self.is_docked is not False:
            raise RuntimeError('언도킹 상태가 확인되지 않아 경로를 계산하지 않습니다.')
        if math.dist(robot, self.target) <= self.standoff:
            raise RuntimeError('이미 설정 거리 안쪽이므로 이동하지 않습니다.')
        for point, yaw in approach_points(self.grid, robot, self.target, self.standoff):
            goal = self.getPoseStamped(list(point), yaw)
            # use_start=False이면 Nav2가 현재 TF 위치를 경로 시작점으로 사용한다.
            path = self.getPath(PoseStamped(), goal, use_start=False)
            if valid_path(path, self.grid, self.target, point, self.standoff):
                self.info(f'접근 목표 ({point[0]:.3f}, {point[1]:.3f}) m · 방향 {yaw:.1f}°')
                return goal
        raise RuntimeError('설정 거리에서 유효한 접근 경로가 없습니다.')

    def isTaskComplete(self):
        # 주행 상태를 조회할 때마다 위치를 확인한다. 별도 cmd_vel은 발행하지 않는다.
        if super().isTaskComplete():
            return True
        xy = self.robot_position()
        if xy is None:
            raise RuntimeError(f'map → base_link TF 오류로 주행 취소 · {self.tf_error}')
        if math.dist(xy, self.target) < minimum_distance(self.standoff):
            raise RuntimeError('RC카 고정 좌표에 너무 가까워져 주행 취소')
        if self.adjusting and (self.latest != self.target or self.is_docked is not False
                               or time.monotonic() - self.last_seen > 4):
            raise RuntimeError('보정 중 웹캠 또는 도킹 상태 이상으로 주행 취소')
        return False

    # 주행 종료 뒤 먼저 인계 가능성을 본다. 아직 보이지 않을 때만 직진 보정 여부를 검토한다.
    def finish_approach(self):
        # 기존 Nav2의 도착 허용 오차로 일찍 멈춘 경우에만 한 번 보정한다.
        self.adjusting = True
        try:
            self.wait_for_motion_ready()
            self.check_target()
            xy = self.wait_for_position(timeout=1)
            if self.detected():
                self.start_follow()
                return True
            distance = math.dist(xy, self.target)
            self.info(f'Nav2 정지 후 RC카 고정 좌표까지 {distance:.2f} m')
            advance = final_advance(self.grid, xy, self.robot_yaw, self.target, self.standoff)
            if not advance:
                return
            if self.is_docked is not False or not self.drive_on_heading_client.server_is_ready():
                raise RuntimeError('언도킹 상태 또는 drive_on_heading 서버를 확인하세요.')
            self.info(f'남은 거리 {advance:.3f} m 저속 보정')
            self.check_before_motion()
            if not self.driveOnHeading(dist=advance, speed=0.04, time_allowance=10):
                raise RuntimeError('직진 보정 요청이 거절되었습니다.')
            if self.monitor_motion():
                return True
            self.check_target()
        finally:
            self.adjusting = False

    def prepare(self):
        # 1. 마커는 계속 기다리되, 차가 보인 뒤에는 지도와 주행 서버를 제한 시간 안에 확인한다.
        if self.auto_follow == self.approach_only:
            raise RuntimeError('auto_follow와 approach_only 중 하나만 true로 지정하세요.')
        self.info('V3.7 · 웹캠 RC카 위치 고정 대기 · 감지 후 자동 출동')
        # 기존 12초 제한은 지도 등 준비 상태에만 적용한다. 차가 없을 때는 계속 대기한다.
        self.wait_for(lambda: self.latest is not None, '웹캠 대기 종료', math.inf)
        self.check_stop()
        if not MIN_STANDOFF <= self.standoff <= 2.0:
            raise RuntimeError(f'standoff는 {MIN_STANDOFF:.2f}~2.0 m 사이로 설정하세요.')
        self.info('웹캠 LOCKED 좌표, 보정 지도, Localization 지도, 도킹 상태 확인 중')
        self.wait_for(lambda: self.latest is not None and self.preview is not None
                      and self.grid is not None and self.is_docked is not None,
                      '웹캠 LOCKED, map, webcam_map, dock_status 및 네임스페이스를 확인하세요.')
        self.target = self.latest
        self.check_target()
        if not free(self.grid, self.target):
            raise RuntimeError('RC카 위치가 지도 밖이거나 점유/미확인 영역입니다.')
        self.info(f'RC카 고정 좌표 {self.target} · 접근 거리 {self.standoff:.2f} m')
        if self.standoff < 0.60:
            self.get_logger().warn('접근 거리는 base_link와 RC카 고정 좌표 사이입니다. 차체 간격을 확인하세요.')

        # RViz에서 지정한 실제 초기 위치를 사용한다. 원점으로 덮어쓰지 않는다.
        self.wait_for(lambda: self.initial_pose_received, 'RViz 2D Pose Estimate를 확인하세요.', 60)
        self.wait_for_position()
        self.wait_for(lambda: self.nav_to_pose_client.server_is_ready()
                      and self.compute_path_to_pose_client.server_is_ready(),
                      'Nav2의 navigate_to_pose 및 compute_path_to_pose를 확인하세요.')
        self.waitUntilNav2Active()
        # 준비 대기 전의 도킹 상태를 그대로 사용하지 않는다.
        self.is_docked = None
        self.wait_for(lambda: self.is_docked is not None, 'dock_status 재수신 실패', 5)
        self.wait_for_position()
        if self.is_docked:
            self.check_stop()
            if self.is_docked is not True:
                raise RuntimeError('도킹 상태 변경 · 출동 중단')
            self.info('자동 언도킹 준비 · 도킹 상태 및 센서 재확인')
            self.check_stop()
            self.check_target()
            self.wait_for_position()
            if self.is_docked:
                if not self.undock_action_client.wait_for_server(timeout_sec=3):
                    raise RuntimeError('언도킹 서버가 없습니다.')
                self.undock()
                if getattr(self, 'undock_status', None) != GoalStatus.STATUS_SUCCEEDED:
                    raise RuntimeError('언도킹 실패')
                self.wait_for(lambda: self.is_docked is False, '언도킹 상태 확인 실패')

    def checked_goal(self):
        # 2. 먼저 접근 가능한 후보를 찾고, 전송 직전에 같은 경로를 다시 검사한다.
        self.check_target()
        # 출발 전과 경로 재검사 후에 각각 모드별 준비 상태를 확인한다.
        self.wait_for_motion_ready()
        goal = self.plan()
        self.check_stop()
        if self.is_docked is not False:
            raise RuntimeError('언도킹 상태 확인 실패')
        self.info('자동 접근 · 출발 직전 경로 재검사')
        self.check_stop()
        self.check_target()
        p = goal.pose.position
        point = (p.x, p.y)
        # 계획을 만든 뒤 로봇이나 주변 상황이 달라질 수 있어서 실제 전송 직전에 경로를 다시 받는다.
        goal.header.stamp = self.get_clock().now().to_msg()
        path = self.getPath(PoseStamped(), goal, use_start=False)
        self.wait_for_motion_ready()
        self.check_target()
        xy = self.wait_for_position()
        if (self.is_docked is not False or math.dist(xy, self.target) <= self.standoff
                or not valid_path(path, self.grid, self.target, point, self.standoff)):
            raise RuntimeError('출발 직전 로봇 위치 또는 경로 재검사 실패')
        self.check_stop()
        return goal

    def check_before_motion(self):
        # 계획이나 위치 확인 중 정지 요청이 오거나 라이다가 끊길 수 있어 전송 직전 다시 검사한다.
        self.check_stop()
        if self.approach_only and not self.scan_ready():
            raise RuntimeError('주행 직전 scan 지연 또는 유효값 없음')

    def approach(self, goal):
        # 3. auto/full에서는 이미 차가 보이면 정지 상태에서 인계한다. approach에서는 detected()가 항상 거짓이다.
        if self.detected():
            self.info('출발 전 이미 RC카 감지 · 접근 목표를 보내지 않고 전환')
            self.start_follow()
            return
        # 자동 모드에서는 goToPose로 요청한 뒤 monitor_motion으로 감시한다. 출발 전에 이미 보이면 이 부분은 생략한다.
        # 경로 계산 결과와 주행 결과를 구분한다.
        self.status = self.goal_handle = self.result_future = None
        goal.header.stamp = self.get_clock().now().to_msg()
        self.check_before_motion()
        if not self.goToPose(goal):
            raise RuntimeError('Nav2 접근 목표 거절')
        if self.monitor_motion():
            return
        if self.standoff < 0.60 and self.finish_approach():
            return
        distance = math.dist(self.wait_for_position(), self.target)
        if self.standoff < 0.60 and abs(distance - self.standoff) > DISTANCE_TOLERANCE + 1e-9:
            raise RuntimeError(f'정지 거리 {distance:.2f} m · 목표 {self.standoff:.2f} m 범위 밖입니다.')
        self.info(f'도착 · 고정된 RC카 좌표까지 추정 거리 {distance:.2f} m')

    def run(self):
        """웹캠 고정 → 출발 준비 → 경로 검사 → 접근. auto/full은 추종 승인까지 확인한다."""
        self.prepare()
        goal = self.checked_goal()
        self.approach(goal)
        # 서비스 응답이 성공일 때만 launch가 추종 노드를 계속 실행하게 한다.
        if self.auto_follow and not self.transferred:
            raise RuntimeError('고정점 접근 종료 · OAK-D 연속 감지 미확인, 자동 추종 미시작')


# TF 토픽을 상대 이름으로 바꿔 해당 로봇의 좌표 변환을 수신한다.
def main():
    args = sys.argv + ['--ros-args', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static']
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = AutoNavigator()
    try:
        node.run()
        return 0
    except (RuntimeError, KeyboardInterrupt) as error:
        node.get_logger().warn(str(error) or '사용자 중단')
        return 1
    finally:
        try:
            if node.result_future is not None and not node.result_future.done():
                node.cancelTask()
            if node.undock_result_future is not None and not node.undock_result_future.done():
                future = node.undock_goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, future, timeout_sec=2)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
