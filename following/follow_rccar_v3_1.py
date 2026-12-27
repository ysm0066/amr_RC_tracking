#!/usr/bin/env python3
# V3.5에서 이 파일은 추종의 공통 기능을 제공한다. 아래 main과 실제 통합 실행의 진입점을 구분하자.
# 영상은 _detect → _remember로, 제어는 V3.4의 _control → V3.3의 _follow_step으로 이어진다.
"""
TurtleBot4 추종 V3.1 · 최초 탐색과 유실 후 재탐색의 회전 수를 설정한다.
프로젝트 루트에서 실행한다. 가중치는 etc/yolo26n_v3_best.pt를 사용한다.

python3 following/follow_rccar_v3_1.py --ros-args -r __ns:=/robot3 -p stage:=detect
python3 following/follow_rccar_v3_1.py --ros-args -r __ns:=/robot3 -p stage:=follow -p aligned:=true -p search_turns:=3
  detect : 영상과 거리만 확인. 언도킹과 속도 발행을 하지 않는다.
  turn   : start를 받으면 필요시 언도킹한 뒤 회전만 한다.
  follow : RGB/Depth 정렬을 확인하고 -p aligned:=true 지정 후 start로 추종.
  handoff: aligned:=true 필요. webcam_to_pose의 Nav2 취소 확인 후에만 추종.
각 단계는 종료 후 다시 선택한다. 단독 추종 시 다른 속도 제어기를 먼저 중지한다.
ros2 topic pub --once --keep-alive 3 /robot3/follow_event std_msgs/msg/String "{data: start}"
ros2 topic pub --once --keep-alive 3 /robot3/follow_event std_msgs/msg/String "{data: stop}"
실행 중 조절 예시 (재시작하면 기본값 또는 실행 인자로 복귀)
ros2 param set /robot3/follow_rccar_v3_1 max_speed 0.2
ros2 param set /robot3/follow_rccar_v3_1 standoff 1.0
ros2 param set /robot3/follow_rccar_v3_1 max_turn_speed 0.5
ros2 param set /robot3/follow_rccar_v3_1 search_turn_speed 0.3
ros2 param set /robot3/follow_rccar_v3_1 search_turns 2.5
Q / ESC : 종료. 화면이 없는 환경은 -p show:=false 사용.
라이다 높이보다 낮은 물체는 감지하지 못할 수 있다.
"""
from pathlib import Path
from collections import namedtuple
import math
import os
import signal
import time

from action_msgs.msg import GoalStatus
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped, TwistStamped
from irobot_create_msgs.action import Undock
from irobot_create_msgs.msg import DockStatus
from message_filters import ApproximateTimeSynchronizer, Subscriber
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_geometry_msgs import do_transform_point
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException
from ultralytics import YOLO

# 조정할 수 있는 값들. 이름 끝의 _M은 미터, _S는 초, _RAD는 라디안 단위다.
CONTROL_PERIOD_S = 0.05     # 제어 타이머의 목표 주기(20 Hz). Nav2의 속도 발행 주기는 별도 설정이다.
DETECT_PERIOD_S = 0.05      # 새 영상이 왔는지 확인하는 주기

DISTANCE_GAIN = 1.0         # 거리 오차 1 m당 전진 속도 (m/s)
DISTANCE_DEADBAND_M = 0.05  # 근접 시 전진을 멈추는 여유 거리다. 방향 정렬을 위한 회전은 가능하다.
TURN_GAIN = 1.5             # 방향 오차 1 rad당 회전 속도 (rad/s)
TURN_DEADBAND_RAD = 0.04    # 방향 오차가 이보다 작으면 회전하지 않는다 (약 2도)
MAX_TURN_SPEED = 0.4        # 최대 회전 속도 (rad/s)
NO_DRIVE_BEARING_RAD = 0.6  # RCcar가 이만큼 옆에 있으면 전진하지 않고 회전만 한다 (약 34도)

OBSTACLE_STOP_M = 0.45      # 로봇 중심에서 앞 장애물까지 이 거리면 전진 금지
CORRIDOR_HALF_WIDTH_M = 0.22  # 로봇이 지나갈 통로 폭의 절반 (로봇 반지름 약 0.17 m + 여유)
ROBOT_RADIUS_M = 0.2        # 이보다 가까운 라이다 점은 로봇 자신의 기둥으로 본다
LIDAR_YAW_RAD = math.pi / 2  # 라이다는 로봇에 90도 돌아간 채 달려 있다
LIDAR_X_M = -0.04           # 라이다는 로봇 중심보다 4 cm 뒤에 있다

SIGHTING_TIMEOUT_S = 0.4    # 관측 유효 시간이다. V3.4는 처리 영상 자체가 늦어지면 PAUSE로 전환한다.
LOST_TIMEOUT_S = 1.5        # 유실 판정에는 이 시간과 아래 LOST_MIN_MISSES를 함께 적용한다.
SENSOR_TIMEOUT_S = 1.0      # 이 시간 동안 데이터가 안 오면 센서가 끊긴 것으로 본다
MIN_HITS = 3                # 오탐지 방지: 연속으로 이만큼 보여야 쫓아가기 시작
SEARCH_TURN_SPEED = 0.25     # 찾을 때 회전 속도 (rad/s)
SEARCH_TURNS = 2.0           # 단독 실행 기본값이다. V3.5와 V3.6 launch는 탐색 한도를 3바퀴로 지정한다.

MIN_DEPTH_M = 0.2           # 이 값 이하의 depth 값은 버린다
MAX_DEPTH_M = 5.0           # 이 값 이상의 depth 값은 버린다

FIXED_FRAME = 'odom'        # RCcar 위치를 기억할 좌표계
ROBOT_FRAME = 'base_link'   # 로봇 몸체 중심
MEMORY_TIMEOUT_S = 2.0      # 여러 대 중 추적 대상을 고르는 데만 사용
ODOM_TIMEOUT_S = 0.5        # odom이 이만큼 끊기면 로봇 위치를 모르므로 기억을 쓰지 않는다
LOST_MIN_MISSES = 4         # RCcar가 없는 영상을 연속으로 이만큼 받아야 놓친 것으로 본다

# 상태 이름. 탐지 영상에 표시되는데 OpenCV는 한글을 그리지 못해서 영어로 적는다.
IDLE = 'IDLE'           # 대기
UNDOCK = 'UNDOCK'       # 언도킹
SEARCH = 'SEARCH'       # 탐색
FOLLOW = 'FOLLOW'       # 추적

# RCcar를 한 번 본 기록. distance는 거리를 재지 못하면 None, bearing은 왼쪽이 +
Sighting = namedtuple('Sighting', 'time distance bearing hits')


# ---------------------------------------------------------------- 계산 함수

# 상자 가장자리의 바닥이 섞이지 않게 중앙을 쓴다. 예를 들어 790, 800, 4200 mm의 중앙값은 800 mm다.
# 카메라 앞쪽으로 잰 깊이 Z를 m로 돌려준다. 유효한 표본이 없으면 거리를 알 수 없다는 뜻으로 None을 준다.
def median_depth_m(depth, box):
    """
    박스 가운데 영역의 거리(m)를 중앙값으로 구한다. 유효한 값이 없으면 None.

    한 픽셀만 읽으면 depth가 0(측정 실패)일 때가 많아서 영역으로 계산한다.
    """
    # box는 YOLO가 찾은 사각형의 왼쪽 위(x1, y1)와 오른쪽 아래(x2, y2) 픽셀이다.
    x1, y1, x2, y2 = box
    # 가장자리에는 배경이 섞이므로 상하좌우 30%씩 잘라 내고 가운데 40%만 쓴다.
    margin_x, margin_y = (x2 - x1) * 0.3, (y2 - y1) * 0.3
    h, w = depth.shape[:2]
    # 박스가 이미지 밖으로 나가도 오류가 나지 않도록 범위를 이미지 안으로 제한한다.
    left, right = max(0, int(x1 + margin_x)), min(w, int(x2 - margin_x) + 1)
    top, bottom = max(0, int(y1 + margin_y)), min(h, int(y2 - margin_y) + 1)
    values = depth[top:bottom, left:right].astype(np.float32)
    if np.issubdtype(depth.dtype, np.integer):
        values = values / 1000.0  # 16UC1은 mm, 32FC1은 m
    # 측정 실패(0, NaN, 무한대)와 너무 가깝거나 먼 값을 뺀다.
    values = values[np.isfinite(values) & (values > MIN_DEPTH_M) & (values < MAX_DEPTH_M)]
    # 평균과 달리 중앙값은 튀는 값이 몇 개 섞여도 거의 흔들리지 않는다.
    return float(np.median(values)) if values.size else None


# 각도 오차로 회전, 거리 오차로 전진 속도를 구한다. V3.5 근접 정렬에서는 회전 성분만 사용한다.
def follow_speed(distance, bearing, standoff, max_speed, front_clearance,
                 max_turn_speed=MAX_TURN_SPEED):
    """
    RCcar의 거리와 방향으로 (전진 속도, 회전 속도)를 구한다.

    후진은 하지 않는다. 거리나 앞쪽 여유 공간을 모르면(None) 전진하지 않는다.
    """
    # 방향: RCcar가 옆에 있을수록 빠르게 돌아 화면 가운데로 맞춘다.
    turn = 0.0
    if abs(bearing) > TURN_DEADBAND_RAD:
        turn = max(-max_turn_speed, min(max_turn_speed, TURN_GAIN * bearing))

    if distance is None or front_clearance is None:
        return 0.0, turn
    # 거리: 목표 거리보다 먼 만큼 빠르게 전진한다.
    error = distance - standoff
    if error < DISTANCE_DEADBAND_M:
        return 0.0, turn
    speed = min(max_speed, DISTANCE_GAIN * error)
    # RCcar가 옆에 있을수록 천천히 가서, 크게 돌다 놓치는 일을 줄인다.
    speed *= max(0.0, 1.0 - abs(bearing) / NO_DRIVE_BEARING_RAD)
    # 장애물에 가까워질수록 느려지고 OBSTACLE_STOP_M에서 0이 된다.
    speed = min(speed, max(0.0, front_clearance - OBSTACLE_STOP_M))
    return speed, turn


# 레이저 광선마다 거리와 각도를 로봇 기준으로 바꿔 진행 통로에 걸리는 점을 찾는다.
def front_clearance_m(ranges, angle_min, angle_increment):
    """라이다 값에서 로봇이 지나갈 통로 안의 가장 가까운 앞쪽 물체까지 거리를 구한다."""
    ranges = np.asarray(ranges, dtype=np.float32)
    # 라이다 각도에 장착 각도를 더해 로봇 기준(앞이 +x, 왼쪽이 +y)으로 바꾼다.
    angles = angle_min + angle_increment * np.arange(ranges.size) + LIDAR_YAW_RAD
    valid = np.isfinite(ranges) & (ranges > 0.0)
    # 전방 데이터가 모두 무효인 경우 빈 통로로 판단하지 않는다.
    if not np.any(valid & (np.cos(angles) > 0.7)):
        return None
    x = ranges[valid] * np.cos(angles[valid]) + LIDAR_X_M
    y = ranges[valid] * np.sin(angles[valid])
    ahead = (x > 0.0) & (np.abs(y) < CORRIDOR_HALF_WIDTH_M) & (np.hypot(x, y) > ROBOT_RADIUS_M)
    return float(x[ahead].min()) if ahead.any() else math.inf


# 카메라에서 얻은 점을 다른 좌표계로 회전·이동시킨 뒤 바닥 평면의 x와 y를 사용한다.
def transform_xy(transform, x, y, z=0.0):
    """TF 변환을 적용하고 (x, y)만 돌려준다."""
    point = PointStamped()
    point.point.x, point.point.y, point.point.z = float(x), float(y), float(z)
    moved = do_transform_point(point, transform).point
    return moved.x, moved.y


# ---------------------------------------------------------------- 노드

# 목표 수락을 기다리는 중에도 정지 요청이 올 수 있다. 나중에 받은 액션 핸들로 취소할 수 있게 기억한다.
class _PendingGoal:
    """언도킹 요청 하나. 수락되기 전에 취소해도 수락되는 즉시 취소되게 한다."""

    def __init__(self, client, on_done):
        self.on_done = on_done
        self.handle = None
        self.cancelled = False
        client.send_goal_async(Undock.Goal()).add_done_callback(self._on_response)

    def _on_response(self, future):
        self.handle = future.result()
        if not self.handle.accepted:
            self.on_done(GoalStatus.STATUS_ABORTED)
            return
        if self.cancelled:
            self.handle.cancel_goal_async()
        self.handle.get_result_async().add_done_callback(
            lambda result: self.on_done(result.result().status))

    def cancel_goal_async(self):
        self.cancelled = True
        if self.handle is not None:
            self.handle.cancel_goal_async()


# ROS 콜백은 등록 순서대로 한 번씩 실행되지 않는다. 구독은 데이터가 올 때, 타이머는 주기적으로 호출된다.
class FollowRccar(Node):

    def __init__(self, node_name='follow_rccar'):
        super().__init__(node_name)

        # --- 실행할 때 "-p 이름:=값"으로 바꿀 수 있는 설정 ---
        self.stage = self.declare_parameter('stage', 'detect').value
        self.show = self.declare_parameter('show', True).value
        self.closing = False
        self.view = None
        self.command = (0.0, 0.0)
        self.search_start = -math.inf
        self.dock_time = -math.inf
        self.aligned = self.declare_parameter('aligned', False).value
        self.handoff = self.stage == 'handoff'
        if self.stage not in ('detect', 'turn', 'follow', 'handoff'):
            raise ValueError('stage는 detect, turn, follow, handoff 중 하나입니다.')
        if self.stage in ('follow', 'handoff') and self.aligned is not True:
            raise ValueError('detect에서 RGB/Depth 정렬을 확인한 뒤 -p aligned:=true 지정')
        self.standoff = self._number('standoff', 0.8)
        self.max_speed = self._number('max_speed', 0.3)
        self.max_turn_speed = self._number('max_turn_speed', MAX_TURN_SPEED)
        self.search_turn_speed = self._number('search_turn_speed', SEARCH_TURN_SPEED)
        self.search_turns = self._number('search_turns', SEARCH_TURNS)
        self.min_confidence = self._number('confidence', 0.6)
        if not 0 < self.min_confidence <= 1:
            raise ValueError('confidence (0, 1]')
        self.tuning_names = ['max_speed', 'standoff', 'max_turn_speed',
                             'search_turn_speed', 'search_turns']
        result = self.validate_parameters_callback(self.get_parameters(self.tuning_names))
        if not result.successful:
            raise ValueError(result.reason)
        self.add_on_set_parameters_callback(self.validate_parameters_callback)
        self.add_post_set_parameters_callback(self.update_parameters_callback)
        self.target_class = 'RCcar'
        weights = Path(__file__).resolve().parent.parent / 'etc' / 'yolo26n_v3_best.pt'
        model_path = os.path.expanduser(self.declare_parameter(
            'model_path', str(weights)).value)

        # --- YOLO 모델 준비 ---
        if not os.path.isfile(model_path):
            raise ValueError(f'YOLO 모델 파일이 없습니다: {model_path}')
        self.model = YOLO(model_path)
        class_ids = [i for i, name in self.model.names.items() if name == self.target_class]
        if not class_ids:
            raise ValueError(f'모델에 "{self.target_class}" 클래스가 없습니다. '
                             f'사용 가능: {list(self.model.names.values())}')
        self.class_id = class_ids[0]
        self._run_yolo(np.zeros((704, 704, 3), np.uint8))  # 첫 추론은 느리므로 미리 한 번 실행

        # --- 상태 값 ---
        self.state = IDLE
        self.docked = None              # 아직 모르면 None
        self.undock_goal = None
        self.search_direction = 1.0     # +1이면 왼쪽, -1이면 오른쪽으로 돌며 찾는다
        self.searched_angle = 0.0
        self.stop_count = 0             # 앞으로 정지 명령을 몇 번 더 보낼지

        self.bridge = CvBridge()
        self.camera_info = None
        self.frame = None               # 아직 처리하지 않은 최신 (rgb, depth) 메시지
        self.frame_time = -math.inf     # 마지막으로 영상을 처리한 시각
        self.sighting = None            # 마지막으로 RCcar를 본 기록
        self.clearance = None
        self.scan_time = -math.inf
        self.handoff_stopped = False
        self.handoff_hits = 0
        self.last_detection = -math.inf

        # --- 토픽: 이름 앞에 "/"가 없어서 __ns:=/robot3이면 /robot3/... 이 된다 ---
        self.create_subscription(String, 'follow_event', self._on_event, 10)
        self.create_subscription(DockStatus, 'dock_status', self._on_dock_status,
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, 'oakd/rgb/camera_info',
                                 self._on_camera_info, qos_profile_sensor_data)
        # 오래된 영상이 쌓이면 반응이 늦어지므로 최신 것만 조금 보관한다.
        latest = QoSProfile(depth=2, reliability=qos_profile_sensor_data.reliability)
        self.rgb_sub = Subscriber(self, CompressedImage, 'oakd/rgb/image_raw/compressed',
                                  qos_profile=latest)
        self.depth_sub = Subscriber(self, Image, 'oakd/stereo/image_raw', qos_profile=latest)
        # day3/3_3_d_depth_to_nav_goal_ts.py와 같은 근사 시각 동기화 방식이다.
        # 각 입력을 최대 5개 보관하며 시간 차이 허용값은 0.1초다. V3.3은 깊이 입력만 압축 토픽으로 교체한다.
        self.sync = ApproximateTimeSynchronizer([self.rgb_sub, self.depth_sub], 5, 0.1)
        self.sync.registerCallback(self._on_frame)

        self.cmd_pub = None
        self.undock_client = None
        if self.stage != 'detect':
            self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel', 1)
        # 인계 모드에서 상태는 주기적으로 발행하고 제어권은 서비스 요청이 승인될 때만 받는다.
        if self.handoff:
            self.status_pub = self.create_publisher(String, 'follow_status', 1)
            self.create_timer(0.1, self.status_callback)
            self.create_service(Trigger, 'follow_takeover', self.takeover_callback)
        elif self.stage != 'detect':
            self.undock_client = ActionClient(self, Undock, 'undock')
        self.debug_pub = self.create_publisher(CompressedImage, 'follow_detection/compressed', 1)
        self.create_timer(CONTROL_PERIOD_S, self._control)
        # YOLO가 도는 동안에도 속도 명령과 stop 처리가 밀리지 않도록 그룹을 분리한다.
        self.create_timer(DETECT_PERIOD_S, self._detect,
                          callback_group=MutuallyExclusiveCallbackGroup())
        prompt = '영상 확인 전용' if self.stage == 'detect' else 'follow_event start 대기'
        if self.handoff:
            prompt = 'OAK-D 감지 중 · webcam_to_pose 전환 대기 (수동 start 비활성)'
        self.get_logger().info(f'{self.stage} | {model_path} | {prompt}')
        self.log_settings()

    def log_settings(self):
        self.get_logger().info(
            f'최대 {self.max_speed} m/s, 유지 거리 {self.standoff} m, '
            f'추종 회전 최대 {self.max_turn_speed} rad/s, 탐색 회전 {self.search_turn_speed} rad/s, '
            f'탐색 한도 {self.search_turns:g}바퀴')

    def _number(self, name, default):
        """숫자 파라미터를 읽는다. 1처럼 정수로 적어도 받아들인다."""
        descriptor = ParameterDescriptor(dynamic_typing=True)
        value = self.declare_parameter(name, default, descriptor).value
        if type(value) not in (float, int):
            raise ValueError(f'{name}에는 숫자를 입력하세요.')
        return float(value)

    def validate_parameters_callback(self, parameters):
        """시작할 때와 실행 중에 같은 범위를 검사한다."""
        for param in parameters:
            if param.name not in self.tuning_names:
                continue
            value = param.value
            if type(value) not in (int, float) or not math.isfinite(value):
                return SetParametersResult(successful=False, reason=f'{param.name}: 유한한 숫자만 허용')
            if param.name == 'max_speed' and not 0 < value <= 0.3:
                return SetParametersResult(successful=False, reason='0 < max_speed <= 0.3 m/s')
            if param.name == 'standoff' and not 0.6 <= value <= 4.0:
                return SetParametersResult(successful=False, reason='0.6 <= standoff <= 4.0 m')
            # 회전 속도 상한은 3_4_a 원본의 각 단계별 속도를 사용한다.
            if param.name == 'max_turn_speed' and not 0 < value <= 1.0:
                return SetParametersResult(successful=False, reason='0 < max_turn_speed <= 1.0 rad/s')
            if param.name == 'search_turn_speed' and not 0 < value <= 0.5:
                return SetParametersResult(successful=False, reason='0 < search_turn_speed <= 0.5 rad/s')
            if param.name == 'search_turns' and not 0 < value <= 3:
                return SetParametersResult(successful=False, reason='0 < search_turns <= 3 바퀴')
        return SetParametersResult(successful=True)

    def update_parameters_callback(self, parameters):
        """ROS가 변경을 승인하면 다음 제어 주기부터 반영한다."""
        changed = False
        for param in parameters:
            if param.name in self.tuning_names:
                setattr(self, param.name, float(param.value))
                changed = True
        if changed:
            self.log_settings()

    # ------------------------------------------------------------ 데이터 받기

    # waiting은 준비 대기, ready는 관측 준비, detected는 인계 가능한 감지, active는 제어권을 받은 상태다.
    def handoff_status(self):
        """대기 중에는 상태만 알리고 Nav2의 속도 명령에 개입하지 않는다."""
        if self.closing or self.handoff_stopped:
            return 'stopped'
        if self.state != IDLE:
            return 'active'
        now = time.monotonic()
        if (self.docked is not False or now - self.dock_time > 3.0
                or now - self.scan_time > SENSOR_TIMEOUT_S or self.clearance is None
                or now - self.odom_time > ODOM_TIMEOUT_S
                or now - self.frame_time > SIGHTING_TIMEOUT_S):
            return 'waiting'
        target = self._current_target()
        if (self.handoff_hits >= MIN_HITS and target is not None
                and target.time == self.last_detection and target.distance is not None
                and math.isfinite(target.distance) and math.isfinite(target.bearing)):
            return 'detected'
        return 'ready'

    def status_callback(self):
        self.status_pub.publish(String(data=self.handoff_status()))

    # 접근 노드가 기존 주행을 취소하는 사이에 차가 사라질 수 있다. 서비스 요청을 받은 시점에 조건을 다시 본다.
    def takeover_callback(self, request, response):
        # Nav2 종료를 기다리는 동안 차가 사라졌다면 제자리 탐색도 시작하지 않는다.
        if self.handoff_status() != 'detected':
            response.message = '새로운 RC카 감지 또는 센서 상태가 확인되지 않아 정지합니다.'
            return response
        self.state = FOLLOW
        response.success = True
        response.message = 'OAK-D 추종 시작'
        self.get_logger().info(response.message)
        return response

    # follow_event는 시작·중단과 같은 단발 명령이다. 자동 인계 모드가 시작되는 곳은 takeover_callback이다.
    def _on_event(self, msg):
        """시작(start)과 정지(stop) 이벤트를 받는다."""
        if self.closing:
            return
        event = msg.data.strip().lower()
        if self.stage == 'detect':
            self.get_logger().info('detect 단계에서는 이동 명령을 무시합니다.')
            return
        if self.handoff and event != 'stop':
            self.get_logger().warn('handoff에서는 webcam_to_pose만 추종을 시작할 수 있습니다.')
        elif event == 'stop':
            self._finish('stop 이벤트를 받아 멈춥니다.')
        elif event == 'start' and self.state == IDLE:
            now = time.monotonic()
            if (self.undock_goal is not None or now - self.dock_time > 3.0
                    or now - self.frame_time > SIGHTING_TIMEOUT_S
                    or now - self.scan_time > SENSOR_TIMEOUT_S or self.clearance is None):
                self.get_logger().warn('도킹 상태, RGB/Depth 및 전방 scan 확인 후 start를 다시 보내세요.')
                return
            self.get_logger().info('start 이벤트 수신')
            self.sighting = None
            self.undock_goal = None
            self.state = UNDOCK
        elif event == 'start':
            self.get_logger().warn('이미 동작 중이라 start를 무시합니다.')
        else:
            self.get_logger().warn(f'알 수 없는 이벤트: "{msg.data}" (start 또는 stop)')

    def _on_dock_status(self, msg):
        self.docked = msg.is_docked
        self.dock_time = time.monotonic()

    def _on_scan(self, msg):
        ranges = np.asarray(msg.ranges)
        valid = (ranges >= msg.range_min) & (ranges <= msg.range_max)
        self.clearance = front_clearance_m(
            np.where(valid, ranges, np.nan), msg.angle_min, msg.angle_increment)
        self.scan_time = time.monotonic()

    def _on_camera_info(self, msg):
        self.camera_info = msg

    # 두 영상이 한 쌍으로 도착한 시각과 YOLO 처리가 끝난 시각은 다르다. V3.3에서 이 콜백을 재정의한다.
    def _on_frame(self, rgb_msg, depth_msg):
        if self.handoff:
            # 시간 동기화와 별개로 두 메시지의 좌표계 이름과 시각을 확인한다.
            stamp = self.get_clock().now()
            if (depth_msg.header.frame_id != rgb_msg.header.frame_id
                    or any(abs((stamp - Time.from_msg(msg.header.stamp)).nanoseconds)
                           > SIGHTING_TIMEOUT_S * 1e9
                           for msg in (rgb_msg, depth_msg))):
                self.get_logger().warn('OAK-D 영상 정렬 또는 시각 확인 필요', throttle_duration_sec=3.0)
                return
        received = time.monotonic()
        if self.handoff:
            age = (stamp - Time.from_msg(rgb_msg.header.stamp)).nanoseconds / 1e9
            received -= max(0.0, age)
        self.frame = (rgb_msg, depth_msg, received)

    # ------------------------------------------------------------ RCcar 찾기

    # 수업 day2/2_4_i_yolov8_obj_det_track.py는 model.track을 사용한다. 여기서는 상자를 검출하고
    # 아래 FollowRccarTf가 기억한 위치와 비교해 추종 대상을 고른다.
    def _run_yolo(self, image):
        """대상 클래스의 [(신뢰도, (x1, y1, x2, y2)), ...]를 돌려준다."""
        result = self.model(image, classes=[self.class_id],
                            imgsz=704, conf=self.min_confidence, verbose=False)[0]
        return [(float(box.conf[0]), tuple(box.xyxy[0].tolist())) for box in result.boxes]

    # 영상 한 쌍을 받아 카메라 정보 확인 → 상자 검출 → 거리 계산 → 위치 기억 순으로 처리한다.
    def _detect(self):
        """영상에서 RCcar를 찾아 거리와 방향을 sighting에 기록한다."""
        # 1) 최신 영상을 꺼낸다.
        frame, self.frame = self.frame, None
        info = self.camera_info
        if frame is None or info is None:
            return
        rgb_msg, depth_msg, now = frame
        if (depth_msg.encoding not in ('16UC1', '32FC1') or not rgb_msg.header.frame_id
                or not math.isfinite(info.k[0]) or info.k[0] <= 0
                or not math.isfinite(info.k[2]) or not 0 <= info.k[2] < info.width
                or not math.isfinite(info.k[4]) or info.k[4] <= 0
                or not math.isfinite(info.k[5]) or not 0 <= info.k[5] < info.height
                or info.header.frame_id != rgb_msg.header.frame_id):
            self.get_logger().error('Depth 단위 또는 RGB CameraInfo 오류', throttle_duration_sec=3.0)
            return
        rgb = cv2.imdecode(np.frombuffer(rgb_msg.data, np.uint8), cv2.IMREAD_COLOR)
        if rgb is None:
            return
        depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')

        # 2) CameraInfo와 RGB 크기, RGB와 깊이 영상의 가로세로 비율을 검사한다.
        # 크기가 맞아도 같은 물체의 픽셀이 겹치는지는 두 영상을 보고 따로 확인해야 한다.
        rgb_h, rgb_w = rgb.shape[:2]
        depth_h, depth_w = depth.shape[:2]
        if (info.width, info.height) != (rgb_w, rgb_h) or \
                abs(rgb_w / rgb_h - depth_w / depth_h) > 0.02:
            self.get_logger().error(
                f'RGB({rgb_w}x{rgb_h}), depth({depth_w}x{depth_h}), '
                f'camera_info({info.width}x{info.height})의 크기가 맞지 않습니다. '
                '로봇의 oakd_pro.yaml에서 RGB/Depth 정렬을 확인하세요.',
                throttle_duration_sec=5.0)
            return
        # now는 영상 쌍에 기록한 시각이다. 통합 실행에서는 V3.3의 _on_frame이 수신 시각에서
        # 두 영상 중 현재 ROS 시각과 차이가 큰 쪽의 시간차를 빼서 전송 지연도 반영한다.

        # 3) 상자 중심이 주점 cx에 있으면 방위각은 0 rad, 왼쪽이면 양수다.
        fx, cx = info.k[0], info.k[2]
        scale = depth_w / rgb_w
        found = []
        regions = []
        for confidence, box in self._run_yolo(rgb):
            bearing = math.atan2(cx - (box[0] + box[2]) / 2, fx)
            z = median_depth_m(depth, [value * factor for value, factor in
                                       zip(box, (scale, depth_h / rgb_h) * 2)])
            # depth는 정면 방향 거리라서, 옆에 있으면 실제 거리는 조금 더 멀다.
            distance = z / math.cos(bearing) if z is not None else None
            # RGB 광학 프레임에서 박스 중심을 3차원 점으로 역투영한다.
            u, v = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
            # 카메라 내부 행렬 K에서 fx, fy는 픽셀 단위 초점거리, cx, cy는 주점이다.
            # 예를 들어 u가 cx와 같으면 광학 좌표 X는 0이다. 로봇 기준의 전방 축과 카메라의 Z축은 TF로 연결한다.
            point = None if z is None else (
                (u - cx) * z / fx, (v - info.k[5]) * z / info.k[4], z)
            found.append((confidence, distance, bearing, point))
            regions.append(box)
            self._draw(rgb, box, confidence, distance)
        # 인계 대기 중에는 거리와 TF까지 유효한 연속 감지만 센다.
        if self.handoff and self.state == IDLE and not self.handoff_stopped:
            self._remember(found, now, rgb_msg.header)
            target = self._current_target()
            if (target is not None and target.time == now and target.distance is not None
                    and math.isfinite(target.distance) and math.isfinite(target.bearing)):
                consecutive = 0 < now - self.last_detection < SIGHTING_TIMEOUT_S
                self.handoff_hits = self.handoff_hits + 1 if consecutive else 1
                self.last_detection = now
            else:
                self.handoff_hits = 0
        elif self.state in (SEARCH, FOLLOW) and now >= self.search_start:
            self._remember(found, now, rgb_msg.header)
        self.frame_time = now
        speed, turn = self.command
        state = self.handoff_status() if self.handoff and self.state == IDLE else self.state
        label = f'{self.stage} / {state}   v={speed:.2f}  w={turn:+.2f}'
        cv2.putText(rgb, label, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 220, 255), 2)
        if self.debug_pub.get_subscription_count() > 0:
            debug = self.bridge.cv2_to_compressed_imgmsg(rgb)
            debug.header = rgb_msg.header
            self.debug_pub.publish(debug)
        if self.show:
            # 오른쪽에 실제 거리 측정 영역을 표시한다.
            meters = depth.astype(np.float32)
            if depth_msg.encoding == '16UC1':
                meters /= 1000.0
            gray = np.clip(np.nan_to_num(meters, nan=0, posinf=0, neginf=0), 0, 5)
            heat = cv2.applyColorMap((gray * 51).astype(np.uint8), cv2.COLORMAP_TURBO)
            heat[gray == 0] = 0
            heat = cv2.resize(heat, (rgb_w, rgb_h), interpolation=cv2.INTER_NEAREST)
            for x1, y1, x2, y2 in regions:
                dx, dy = (x2-x1)*0.3, (y2-y1)*0.3
                cv2.rectangle(heat, (int(x1+dx), int(y1+dy)), (int(x2-dx), int(y2-dy)),
                              (255, 255, 255), 2)
            self.view = np.hstack((rgb, heat))

    # 이 기본 구현은 관측 시각과 연속 검출 수를 갱신한다. 아래 자식 클래스가 같은 이름으로 대상 선택 과정을 추가한다.
    def _remember(self, found, now, header):
        """찾은 것 중 한 대를 골라 sighting에 기록한다. 연속으로 본 횟수(hits)도 센다."""
        last = self.sighting
        if not found:
            if last is not None:
                self.sighting = last._replace(hits=0)
            return
        if last is not None and now - last.time < LOST_TIMEOUT_S:
            # 쫓던 중이면 방금 본 방향과 가장 가까운 것을 같은 RCcar로 본다.
            _, distance, bearing, _ = min(found, key=lambda f: abs(f[2] - last.bearing))
            hits = last.hits + 1
        else:
            _, distance, bearing, _ = max(found, key=lambda f: f[0])
            hits = 1
        self.sighting = Sighting(now, distance, bearing, hits)

    def _draw(self, image, box, confidence, distance):
        x1, y1, x2, y2 = (int(value) for value in box)
        label = f'{self.target_class} {confidence:.2f} '
        label += f'{distance:.2f}m' if distance is not None else 'no depth'
        cv2.rectangle(image, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.putText(image, label, (x1, max(15, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

    # ------------------------------------------------------------ 로봇 움직이기

    # 대기와 종료 등 공통 상태를 처리한다. 통합 추종 중 영상이 늦을 때의 처리는 V3.4에서 먼저 확인한다.
    def _control(self):
        """0.05초마다 현재 상태에 맞는 속도를 정해 보낸다."""
        if self.closing and self.state != IDLE:
            return
        if self.state == IDLE:
            # 대기 중에 계속 0을 보내면 키보드 조종 등을 방해하므로 몇 번만 보낸다.
            if self.stop_count > 0:
                self.stop_count -= 1
                self._drive(0.0, 0.0)
        elif self.state == UNDOCK:
            self._undock_step()
        elif (time.monotonic() - self.frame_time > SIGHTING_TIMEOUT_S
              or time.monotonic() - self.scan_time > SENSOR_TIMEOUT_S
              or self.clearance is None):
            self._finish('영상 또는 전방 scan 확인 필요.')
        elif self.state == SEARCH:
            self._search_step()
        else:
            self._follow_step()

    # 직접 속도를 발행하는 지점이다. speed는 전진 속도(m/s), turn은 회전 속도(rad/s)다.
    def _drive(self, speed, turn):
        if self.cmd_pub is None:
            return
        if self.closing:
            speed = turn = 0.0
        if self.stage not in ('follow', 'handoff'):
            speed = 0.0
        if not math.isfinite(speed) or not math.isfinite(turn):
            speed = turn = 0.0
        self.command = (speed, turn)
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(speed)
        msg.twist.angular.z = float(turn)
        self.cmd_pub.publish(msg)

    # 상태를 종료하고 정지 명령을 처리한다. 현장에서는 바퀴가 실제로 멈췄는지도 확인한다.
    def _finish(self, reason):
        """로봇을 멈추고 대기 상태로 돌아간다."""
        if self.handoff:
            self.handoff_stopped = True
            if not self.closing:
                reason += ' 다시 시도할 때는 handoff 노드를 재실행하세요.'
            if self.state == IDLE:
                self.get_logger().warn(reason)
                return
        self.state = IDLE
        self.stop_count = 10
        self._drive(0.0, 0.0)
        if self.undock_goal is not None:
            self.undock_goal.cancel_goal_async()
        self.get_logger().warn(reason)

    def _age(self):
        """RCcar를 마지막으로 본 뒤 지난 시간(초)."""
        return time.monotonic() - self.sighting.time if self.sighting else math.inf

    def _current_target(self):
        """지금 믿을 수 있는 RCcar의 거리와 방향. 본 지 오래됐으면 None."""
        return self.sighting if self._age() < SIGHTING_TIMEOUT_S else None

    def _is_lost(self):
        return self._age() > LOST_TIMEOUT_S

    # --- 언도킹

    def _undock_step(self):
        if (time.monotonic() - self.frame_time > SIGHTING_TIMEOUT_S
                or time.monotonic() - self.scan_time > SENSOR_TIMEOUT_S
                or self.clearance is None):
            self._finish('센서 수신 상태를 확인하세요. 언도킹 취소 요청')
        elif self.docked is None or (self.docked and not self.undock_client.server_is_ready()):
            self._finish('언도킹 서버 또는 로봇 연결을 확인하세요.')
        elif not self.docked and self.undock_goal is None:
            self._start_search()
        elif self.undock_goal is None:
            self.get_logger().info('언도킹합니다.')
            self.undock_goal = _PendingGoal(self.undock_client, self._on_undocked)

    def _on_undocked(self, status):
        """언도킹이 끝나면 불린다."""
        self.undock_goal = None
        if self.state != UNDOCK:
            return      # 그 사이에 stop을 받았다
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._start_search()
        else:
            self._finish('언도킹에 실패했습니다.')

    # --- 탐색

    # 유실 직전의 관측을 새 탐색의 성공으로 오해하지 않도록 탐색 시작 시각을 새로 잡는다.
    def _start_search(self):
        self.search_start = time.monotonic()
        self.sighting = None
        self.misses = 0
        self.state = SEARCH
        # 처음 시작하거나 차를 놓쳐 재탐색할 때마다 0바퀴부터 다시 센다.
        self.searched_angle = 0.0
        self.get_logger().info(f'{self.target_class}를 찾는 중입니다.')

    # 회전 한도는 명령으로 누적한 양이다. 미끄러짐이 있으면 실제 바퀴가 만든 회전량과 다를 수 있다.
    def _search_step(self):
        """제자리에서 돌며 찾는다. 보이면 그쪽을 바라보며 확인한다."""
        target = self._current_target()
        if target is not None and target.time >= self.search_start:
            if target.hits >= MIN_HITS:
                self.state = FOLLOW
                self.get_logger().info(f'{self.target_class} 발견! 쫓아갑니다.')
            # 확인하는 동안에는 전진하지 않고 방향만 맞춘다.
            _, turn = follow_speed(None, target.bearing, self.standoff, 0.0, None,
                                   self.max_turn_speed)
            self._drive(0.0, turn)
            return
        # 한 바퀴는 2π 라디안이다. 실제 회전각은 바닥 상태 등에 따라 달라질 수 있다.
        # 속도 명령 × 제어 주기를 누적하므로 도중에 속도를 바꿔도 이전 회전량을 유지한다.
        if self.searched_angle >= self.search_turns * math.tau:
            self._finish(f'{self.search_turns:g}바퀴 탐색 한도 도달 · {self.target_class} 미발견')
            return
        self.searched_angle += self.search_turn_speed * CONTROL_PERIOD_S
        self._drive(0.0, self.search_direction * self.search_turn_speed)

    # --- 추적

    # 기본 구현의 직접 제어다. V3.5의 Nav2 추종 경로는 V3.3의 같은 이름 함수에서 확인한다.
    def _follow_step(self):
        """거리와 방향을 유지하며 쫓아간다."""
        if self._is_lost():
            self.get_logger().warn(f'{self.target_class}를 놓쳤습니다.')
            self._drive(0.0, 0.0)
            self._start_search()
            return
        target = self._current_target()
        if target is None or target.hits < MIN_HITS or target.time < self.search_start:
            self._drive(0.0, 0.0)
            return
        # 마지막으로 본 쪽을 기억해 두었다가, 놓치면 그쪽부터 찾는다.
        self.search_direction = 1.0 if target.bearing >= 0.0 else -1.0

        clearance = self.clearance
        if time.monotonic() - self.scan_time > SENSOR_TIMEOUT_S:
            clearance = None
            self.get_logger().warn('라이다 데이터가 없어 전진하지 않습니다.',
                                   throttle_duration_sec=3.0)
        speed, turn = follow_speed(
            target.distance, target.bearing, self.standoff, self.max_speed, clearance,
            self.max_turn_speed)
        self._drive(speed, turn)

        distance = '측정 불가' if target.distance is None else f'{target.distance:.2f} m'
        # 장애물 앞에서는 서서히 느려지므로 정지 거리보다 조금 앞에서부터 알려 준다.
        near = clearance is not None and clearance < OBSTACLE_STOP_M + 0.05
        blocked = ' (앞에 장애물!)' if near else ''
        self.get_logger().info(
            f'거리 {distance}, 방향 {math.degrees(target.bearing):+.0f}도, '
            f'속도 {speed:.2f} m/s{blocked}', throttle_duration_sec=1.0)


# 로봇이 움직이면 같은 물체도 화면에서 위치가 바뀐다. 촬영 시점에 odom에 옮겨 두면 현재 로봇 위치와 비교할 수 있다.
class FollowRccarTf(FollowRccar):

    def __init__(self):
        super().__init__('follow_rccar_v3_1')
        self.target_xy = None           # 기억한 RCcar 위치 (odom 좌표)
        self.target_time = -math.inf    # 그 위치를 본 시각
        self.misses = 0                 # RCcar가 없는 영상을 연속으로 받은 횟수
        self.odom_time = -math.inf      # 마지막으로 odom을 받은 시각

        # 여기서는 로봇별 TF를 직접 구독해 변환을 저장하고 odom 갱신 시각도 기록한다.
        # 이름 앞에 "/"가 없으므로 __ns:=/robot3이면 자동으로 /robot3/tf가 된다.
        self.tf_buffer = Buffer()
        group = MutuallyExclusiveCallbackGroup()
        self.create_subscription(TFMessage, 'tf', self._on_tf, QoSProfile(depth=100),
                                 callback_group=group)
        # 정적 변환은 자주 발행되지 않아 늦게 구독해도 이전 값을 받도록 transient local을 쓴다.
        self.create_subscription(
            TFMessage, 'tf_static', self._on_tf_static,
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=group)

    # ------------------------------------------------------------ TF 받기

    def _on_tf(self, msg):
        for transform in msg.transforms:
            self.tf_buffer.set_transform(transform, 'robot')
            if (transform.header.frame_id, transform.child_frame_id) == (FIXED_FRAME, ROBOT_FRAME):
                self.odom_time = time.monotonic()

    def _on_tf_static(self, msg):
        for transform in msg.transforms:
            self.tf_buffer.set_transform_static(transform, 'robot')

    # ------------------------------------------------------------ 1. 카메라 → odom

    # 최근 기억이 있으면 그 점에 가장 가까운 후보를 선택하고 기억이 오래됐으면 신뢰도를 사용한다.
    # 비슷한 차가 서로 교차할 때 동일한 차라는 보장은 없다.
    def _remember(self, found, now, header):
        """찾은 RCcar의 위치를 odom 좌표로 바꿔 기억한다."""
        self.misses = 0 if found else self.misses + 1
        measured = [f for f in found if f[1] is not None]
        transform = self._camera_to_odom(header) if measured else None
        if transform is None:
            self.target_xy = None
            # 기본 클래스에 후보 처리를 맡긴다. odom 위치가 없으면 _current_target에서 거리를 None으로 돌려준다.
            super()._remember(found, now, header)
            return

        candidates = [(f, transform_xy(transform, *f[3])) for f in measured]
        if self.target_xy is not None and now - self.target_time < MEMORY_TIMEOUT_S:
            # 여러 대가 보이면 직전 위치와 가장 가까운 차를 같은 대상으로 가정한다.
            chosen, xy = min(candidates, key=lambda c: math.dist(c[1], self.target_xy))
        else:
            chosen, xy = max(candidates, key=lambda c: c[0][0])
        super()._remember([chosen], now, header)
        self.target_xy, self.target_time = xy, now

    # 촬영 후 로봇이 회전했더라도 관측 당시의 방향을 사용하려고 영상의 stamp로 변환을 조회한다.
    def _camera_to_odom(self, header):
        """사진을 찍은 시각의 카메라 → odom 변환. 구할 수 없으면 None."""
        try:
            # 찍은 시각을 써야 로봇이 움직이는 중에 찍은 사진도 위치가 맞는다.
            return self.tf_buffer.lookup_transform(
                FIXED_FRAME, header.frame_id, Time.from_msg(header.stamp),
                timeout=Duration(seconds=0.2))
        except TransformException as error:
            self.get_logger().warn(f'TF 변환 실패: {error}', throttle_duration_sec=3.0)
            return None

    # ------------------------------------------------------------ 2. odom → 로봇

    # 이번에는 현재 로봇 기준으로 바꾼다. hypot(x,y)는 평면 거리, atan2(y,x)는 차량을 바라볼 방향이다.
    def _current_target(self):
        """기억한 위치가 지금 로봇에서 몇 m, 어느 방향인지 계산한다."""
        now = time.monotonic()
        last = self.sighting
        target_time = self.target_time
        xy = self.target_xy
        usable = (last is not None and xy is not None
                  and target_time == last.time             # 마지막에 거리까지 쟀고
                  and now - target_time < SIGHTING_TIMEOUT_S
                  and now - self.odom_time < ODOM_TIMEOUT_S)     # 로봇 위치도 최신일 때
        if last is None or not last.hits:
            return None
        if not usable:
            # TF가 없으면 영상 방향만 사용하고 전진은 금지한다.
            target = super()._current_target()
            return target._replace(distance=None) if target else None
        try:
            transform = self.tf_buffer.lookup_transform(ROBOT_FRAME, FIXED_FRAME, Time())
        except TransformException:
            # TF가 없으면 영상 방향만 사용하고 전진은 금지한다.
            target = super()._current_target()
            return target._replace(distance=None) if target else None
        x, y = transform_xy(transform, *xy)
        return Sighting(last.time, math.hypot(x, y), math.atan2(y, x), last.hits)

    # 새 영상이 계속 들어오면서 차가 여러 번 빠진 경우다. 영상 자체가 끊기면 V3.4에서 별도로 멈춘다.
    def _is_lost(self):
        """영상이 안 온 것과, 영상은 왔는데 RCcar가 없는 것을 구분한다."""
        return self.misses >= LOST_MIN_MISSES and self._age() > LOST_TIMEOUT_S

    def _start_search(self):
        self.target_xy = None   # 놓친 위치는 잊고 새로 찾는다
        super()._start_search()


def main():
    # 기본 설정에서는 Ctrl+C 즉시 ROS 통신이 끊겨 정지 명령을 보낼 수 없다.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)  # kill로 꺼도 같은 방법으로 정리
    try:
        node = FollowRccarTf()
    except ValueError as error:
        print(f'[follow_rccar_v3_1] {error}')
        rclpy.shutdown()
        return 1

    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    title = 'RCcar V3.1 | RGB + Depth | Q / ESC'
    try:
        if node.show:
            cv2.namedWindow(title, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(title, 1120, 480)
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.02)
            if node.show:
                if node.view is not None and time.monotonic() - node.frame_time < SENSOR_TIMEOUT_S:
                    cv2.imshow(title, node.view)
                else:
                    waiting = np.zeros((480, 1120, 3), np.uint8)
                    cv2.putText(waiting, 'Waiting for RGB + depth + camera_info ...',
                                (40, 220), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 210, 255), 2)
                    cv2.imshow(title, waiting)
                if (cv2.waitKey(1) & 255 in (27, ord('q'), ord('Q'))
                        or cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok() and node.cmd_pub is not None:
            node.closing = True
            node._finish('종료합니다.')
            # 언도킹 취소 응답을 처리하며 정지 명령을 반복한다.
            end = time.monotonic() + 0.5
            while time.monotonic() < end:
                executor.spin_once(timeout_sec=0.02)
        executor.shutdown()
        if rclpy.ok() and node.cmd_pub is not None and (not node.handoff or node.stop_count > 0):
            node._drive(0.0, 0.0)
        node.destroy_node()
        if node.show:
            cv2.destroyAllWindows()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
