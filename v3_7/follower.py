"""OAK-D 추종 노드. 영상은 process_frame, 로봇 동작은 control_callback부터 읽는다.

detect는 화면 확인, turn과 follow는 수동 시작, handoff는 접근 노드의 서비스 요청으로 시작한다.
"""
import math
import os
from pathlib import Path
import signal
import sys
import time

from action_msgs.msg import GoalStatus
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import TwistStamped
from irobot_create_msgs.action import Undock
from irobot_create_msgs.msg import DockStatus
from message_filters import ApproximateTimeSynchronizer, Subscriber
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from ultralytics import YOLO

from . import vision
from .dummy import FixedDummy
from .navigation import NavGoals
from .sensors import SENSOR_TIMEOUT_S, SIGHTING_TIMEOUT_S, front_clearance_m, sensor_error
from .tracking import Tracker

# 조정할 수 있는 값들. 이름 끝의 _M은 미터, _S는 초, _RAD는 라디안 단위다.
CONTROL_PERIOD_S = 0.05     # 제어 타이머의 목표 주기(20 Hz). Nav2의 속도 발행 주기는 별도 설정이다.
DETECT_PERIOD_S = 0.05      # 새 영상이 왔는지 확인하는 주기

DISTANCE_DEADBAND_M = 0.05  # 근접 시 전진을 멈추는 여유 거리다. 방향 정렬을 위한 회전은 가능하다.
TURN_GAIN = 1.5             # 방향 오차 1 rad당 회전 속도 (rad/s)
TURN_DEADBAND_RAD = 0.04    # 방향 오차가 이보다 작으면 회전하지 않는다 (약 2도)
MAX_TURN_SPEED = 0.4        # 최대 회전 속도 (rad/s)
MIN_HITS = 3                # 오탐지 방지: 연속으로 이만큼 보여야 쫓아가기 시작
SEARCH_TURN_SPEED = 0.25     # 찾을 때 회전 속도 (rad/s)
SEARCH_TURNS = 2.0           # 단독 실행 기본값이다. 통합 launch는 탐색 한도를 3바퀴로 지정한다.
PAUSE_LIMIT_S = 2.0

# 상태 이름. 탐지 영상에 표시되는데 OpenCV는 한글을 그리지 못해서 영어로 적는다.
IDLE = 'IDLE'           # 대기
UNDOCK = 'UNDOCK'       # 언도킹
SEARCH = 'SEARCH'       # 탐색
FOLLOW = 'FOLLOW'       # 추적
PAUSE = 'PAUSE'         # 영상 지연으로 정지하고 새 영상과 목표 취소를 기다리는 상태


class NavFollower(Node):
    """두 타이머를 중심으로 읽는다.

    process_frame은 무엇이 어디에 있는지 기록한다.
    control_callback은 기록을 보고 정지, 회전, Nav2 목표 전송을 선택한다.
    """
    def __init__(self):
        super().__init__('follow_rccar_v3_7')
        model_path = self.load_parameters()
        self.load_model(model_path)

        # 주행 상태와 관측을 분리한다. 추종 중에도 로봇과 RC카의 위치는 계속 바뀐다.
        self.tracker = Tracker(self)
        self.dummy = FixedDummy(self) if self.dummy_id is not None else None
        self.planner = NavGoals(self) if self.stage in ('follow', 'handoff') else None
        self.route_state = 'WAIT'
        self.shutdown_started = False
        self.rgb_time = self.depth_time = -math.inf
        self.closing = False
        self.view = None
        self.command = (0.0, 0.0)
        self.search_start = -math.inf
        self.dock_time = -math.inf
        self.state = IDLE
        self.docked = None              # 아직 모르면 None
        self.undock_goal = None
        self.search_direction = 1.0     # +1이면 왼쪽, -1이면 오른쪽으로 돌며 찾는다
        self.searched_angle = 0.0
        self.stop_count = 0             # 앞으로 정지 명령을 몇 번 더 보낼지

        self.bridge = CvBridge()
        self.camera_info = None
        self.frame = None               # 최신 RGB 메시지, 깊이 배열, 관측 시각을 한 쌍씩 처리한다.
        self.frame_time = -math.inf     # 처리한 마지막 영상의 관측 시각
        self.clearance = None
        self.scan_time = -math.inf
        self.handoff_stopped = False
        self.handoff_hits = 0
        self.last_detection = -math.inf

        # 상대 토픽 이름은 __ns:=/robot3 설정에서 /robot3/... 로 연결된다.
        self.create_subscription(String, 'follow_event', self.event_callback, 10)
        self.create_subscription(DockStatus, 'dock_status', self.dock_callback,
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.scan_callback, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, 'oakd/rgb/camera_info',
                                 self.camera_info_callback, qos_profile_sensor_data)
        # 오래된 영상이 쌓이면 반응이 늦어지므로 최신 것만 조금 보관한다.
        latest = QoSProfile(depth=2, reliability=qos_profile_sensor_data.reliability)
        self.rgb_sub = Subscriber(self, CompressedImage, 'oakd/rgb/image_raw/compressed',
                                  qos_profile=latest)
        # day3의 synced_callback처럼 촬영 시각이 가까운 두 영상을 묶는다.
        # 여기서는 두 토픽 모두 압축 형식이다. 각 큐에 5장, 허용 시간차는 0.1초다.
        self.depth_sub = Subscriber(self, CompressedImage, 'oakd/stereo/image_raw/compressedDepth',
                                    qos_profile=qos_profile_sensor_data)
        self.rgb_sub.registerCallback(self.rgb_callback)
        self.depth_sub.registerCallback(self.depth_callback)
        self.sync = ApproximateTimeSynchronizer([self.rgb_sub, self.depth_sub], 5, 0.1)
        self.sync.registerCallback(self.synced_callback)

        self.cmd_pub = None
        self.undock_client = None
        if self.stage != 'detect':
            self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel', 1)
        # 인계 모드에서 상태는 주기적으로 발행하고 제어권은 서비스 요청이 승인될 때만 받는다.
        if self.handoff:
            self.status_pub = self.create_publisher(String, 'follow_status', 1)
            self.create_timer(0.1, self.status_callback)
            self.create_service(Trigger, 'follow_takeover', self.takeover_callback)
        elif self.stage == 'follow':
            self.undock_client = ActionClient(self, Undock, 'undock')
        self.debug_pub = self.create_publisher(CompressedImage, 'follow_detection/compressed', 1)
        self.create_timer(CONTROL_PERIOD_S, self.control_callback)
        # YOLO가 도는 동안에도 속도 명령과 stop 처리가 밀리지 않도록 그룹을 분리한다.
        self.create_timer(DETECT_PERIOD_S, self.process_frame,
                          callback_group=MutuallyExclusiveCallbackGroup())
        prompt = '영상 확인 전용' if self.stage == 'detect' else 'follow_event start 대기'
        if self.handoff:
            prompt = 'OAK-D 감지 중 · approach 전환 대기 (수동 start 비활성)'
        self.get_logger().info(f'{self.stage} | {model_path} | {prompt}')
        self.log_settings()

    def load_parameters(self):
        # 실행할 때 -p 이름:=값으로 바꿀 수 있다.
        self.stage = self.declare_parameter('stage', 'detect').value
        self.show = self.declare_parameter('show', True).value
        self.aligned = self.declare_parameter('aligned', False).value
        self.handoff = self.stage == 'handoff'
        if self.stage not in ('detect', 'turn', 'follow', 'handoff'):
            raise ValueError('stage는 detect, turn, follow, handoff 중 하나입니다.')
        if self.stage in ('follow', 'handoff') and self.aligned is not True:
            raise ValueError('detect에서 RGB/Depth 정렬을 확인한 뒤 -p aligned:=true 지정')
        self.standoff = self._number('standoff', 0.8)
        # 기존 실행 인자와 호환한다. 실제 Nav2 전진 속도는 외부 controller_server에서 정한다.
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
        return os.path.expanduser(self.declare_parameter('model_path', str(weights)).value)

    def load_model(self, model_path):
        if not os.path.isfile(model_path):
            raise ValueError(f'YOLO 모델 파일이 없습니다: {model_path}')
        self.model = YOLO(model_path)
        class_ids = [i for i, name in self.model.names.items() if name == self.target_class]
        if not class_ids:
            raise ValueError(f'모델에 "{self.target_class}" 클래스가 없습니다. '
                             f'사용 가능: {list(self.model.names.values())}')
        self.class_id = class_ids[0]
        self.dummy_id = None
        vision.detect(self.model, np.zeros((704, 704, 3), np.uint8),
                      self.class_id, None, self.min_confidence)  # 첫 추론 지연을 줄인다.
        if self.declare_parameter('dummy_avoidance', False).value:
            if not self.aligned:
                raise ValueError('더미 회피에는 정렬된 RGB-D가 필요합니다.')
            self.dummy_id = next((i for i, name in self.model.names.items()
                                  if name.lower() == 'dummy'), None)
            if self.dummy_id is None:
                raise ValueError('모델에 dummy 클래스가 없습니다.')

    def log_settings(self):
        self.get_logger().info(f'유지 거리 {self.standoff} m · 탐색 {self.search_turns:g}바퀴 '
                               f'{self.search_turn_speed} rad/s · 주행 속도는 Nav2 설정 적용')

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
            # 회전 속도 상한은 단계별로 검사한다.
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

    # 1. 센서 콜백은 최신 자료만 저장한다. 무거운 YOLO 추론은 별도 타이머가 맡는다.
    def dock_callback(self, msg):
        self.docked = msg.is_docked
        self.dock_time = time.monotonic()

    def scan_callback(self, msg):
        ranges = np.asarray(msg.ranges)
        valid = (ranges >= msg.range_min) & (ranges <= msg.range_max)
        self.clearance = front_clearance_m(
            np.where(valid, ranges, np.nan), msg.angle_min, msg.angle_increment)
        self.scan_time = time.monotonic() - self.age(msg.header)

    def camera_info_callback(self, msg):
        self.camera_info = msg

    def age(self, header):
        return abs((self.get_clock().now() - Time.from_msg(header.stamp)).nanoseconds / 1e9)

    def rgb_callback(self, msg):
        self.rgb_time = time.monotonic() - self.age(msg.header)

    def depth_callback(self, msg):
        self.depth_time = time.monotonic() - self.age(msg.header)

    # 늦은 두 영상 중 더 오래된 쪽을 기준으로 판단한다. 두 메시지가 같은 광학 좌표계를 가리키는지도 검사한다.
    def synced_callback(self, rgb, depth):
        # 시간 동기화 외에 광학 프레임, 촬영 시각, 압축 형식도 검증한다.
        received = time.monotonic()
        age = max(self.age(rgb.header), self.age(depth.header))
        if age > SIGHTING_TIMEOUT_S:
            return
        if not rgb.header.frame_id or depth.header.frame_id != rgb.header.frame_id:
            self.get_logger().warn('RGB와 Depth 광학 프레임 불일치', throttle_duration_sec=2.)
            return
        try:
            image = vision.decode_depth(depth)
        except (ValueError, cv2.error) as error:
            self.get_logger().warn(f'Depth 오류 · {error}', throttle_duration_sec=2.)
            return
        # 전송 지연까지 포함해 관측이 오래됐는지 판단한다. TF에는 RGB 원본 시각을 쓴다.
        self.frame = (rgb, image, received - age)

    def process_frame(self):
        """한 쌍을 한 번만 처리한다. 더미는 지도에, RC카는 추종용 기억에 보낸다."""
        frame, self.frame = self.frame, None
        info = self.camera_info
        if frame is None or info is None:
            return
        msg, depth, now = frame
        try:
            rgb = vision.decode_rgb(msg, depth, info)
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=3.)
            return

        cars, dummies = vision.detect(self.model, rgb, self.class_id, self.dummy_id, self.min_confidence)
        if self.dummy:
            self.dummy.observe(dummies, rgb, depth, info, msg.header, now)
        found = vision.measure_cars(cars, rgb, depth, info)
        self.update_target(found, now, msg.header)
        self.frame_time = now
        self.show_result(rgb, depth, cars, msg.header)

    def update_target(self, found, now, header):
        # 인계 대기 중에는 거리와 TF까지 유효한 연속 감지만 센다.
        if self.handoff and self.state == IDLE and not self.handoff_stopped:
            self.tracker.remember(found, now, header)
            target = self.tracker.current_target()
            # 직전 프레임에 남은 차를 두 번 세지 않도록 이번 관측 시각과 비교한다.
            # 연속 검출은 인계 준비 조건이다. 실제 FOLLOW 전환은 takeover_callback이 맡는다.
            if (target is not None and target.time == now and target.distance is not None
                    and math.isfinite(target.distance) and math.isfinite(target.bearing)):
                consecutive = 0 < now - self.last_detection < SIGHTING_TIMEOUT_S
                self.handoff_hits = self.handoff_hits + 1 if consecutive else 1
                self.last_detection = now
            else:
                self.handoff_hits = 0
        elif self.state in (SEARCH, FOLLOW) and now >= self.search_start:
            self.tracker.remember(found, now, header)

    def show_result(self, rgb, depth, cars, header):
        # 화면의 v와 w는 이 노드의 직접 명령이다. Nav2가 계산한 실제 주행 속도와는 다르다.
        speed, turn = self.command
        state = self.handoff_status() if self.handoff and self.state == IDLE else self.state
        label = f'{self.stage} / {state}   v={speed:.2f}  w={turn:+.2f}'
        cv2.putText(rgb, label, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 220, 255), 2)
        if self.debug_pub.get_subscription_count() > 0:
            debug = self.bridge.cv2_to_compressed_imgmsg(rgb)
            debug.header = header
            self.debug_pub.publish(debug)
        if self.show:
            self.view = vision.depth_view(rgb, depth, cars)
            if self.state == FOLLOW:
                cv2.putText(self.view, 'Nav2 ' + self.route_state, (8, 50), 0, .65, (0, 255, 255), 2)

    # 2. 접근 노드가 상태를 읽고 인계를 요청한다. 승인 전에는 접근 주행에 개입하지 않는다.
    # waiting은 준비 대기, ready는 관측 준비, detected는 인계 가능한 감지, active는 제어권을 받은 상태다.
    def handoff_status(self):
        """대기 중에는 상태만 알리고 Nav2의 속도 명령에 개입하지 않는다."""
        if self.dummy and not self.dummy.ready():
            return 'stopped' if self.dummy.fault else 'blocked'
        if self.closing or self.handoff_stopped:
            return 'stopped'
        if self.state != IDLE:
            return 'active'
        now = time.monotonic()
        if (self.docked is not False or now - self.dock_time > 3.0
                or now - self.scan_time > SENSOR_TIMEOUT_S or self.clearance is None
                or not self.tracker.odom_ready()
                or now - self.frame_time > SIGHTING_TIMEOUT_S):
            return 'waiting'
        if not self.navigation_ready() or self.planner.busy():
            return 'waiting'
        target = self.tracker.current_target()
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
    def event_callback(self, msg):
        """시작(start)과 정지(stop) 이벤트를 받는다."""
        if self.closing:
            return
        event = msg.data.strip().lower()
        if event == 'start' and self.state == IDLE and self.stage in ('turn', 'follow'):
            if self.planner and self.planner.busy():
                self.get_logger().warn('Nav2 종료 대기 중 · 종료 후 다시 start')
                return
            reason = self.sensor_issue()
            if reason:
                self.get_logger().warn('시작 보류 · ' + reason)
                return
            if not self.navigation_ready():
                self.get_logger().warn('시작 보류 · map → base_link, global_costmap, navigate_to_pose 확인')
                return
        if self.stage == 'detect':
            self.get_logger().info('detect 단계에서는 이동 명령을 무시합니다.')
            return
        if self.handoff and event != 'stop':
            self.get_logger().warn('handoff에서는 approach만 추종을 시작할 수 있습니다.')
        elif event == 'stop':
            self._finish('stop 이벤트를 받아 멈춥니다.')
        elif event == 'start' and self.state == IDLE:
            now = time.monotonic()
            if (self.undock_goal is not None or now - self.dock_time > 3.0
                    or now - self.frame_time > SIGHTING_TIMEOUT_S
                    or now - self.scan_time > SENSOR_TIMEOUT_S or self.clearance is None):
                self.get_logger().warn('도킹 상태, RGB/Depth 및 전방 scan 확인 후 start를 다시 보내세요.')
                return
            # turn은 제자리 회전 시험이다. 도크에서 빠져나오는 이동도 자동으로 요청하지 않는다.
            if self.stage == 'turn':
                if self.docked is not False:
                    self.get_logger().warn('turn은 도크 밖에서만 시작할 수 있습니다.')
                    return
                self._start_search()
                return
            self.get_logger().info('start 이벤트 수신')
            self.tracker.sighting = None
            self.undock_goal = None
            self.state = UNDOCK
        elif event == 'start':
            self.get_logger().warn('이미 동작 중이라 start를 무시합니다.')
        else:
            self.get_logger().warn(f'알 수 없는 이벤트: "{msg.data}" (start 또는 stop)')

    def navigation_ready(self):
        return self.planner is None or (self.planner.ready() and self.tracker.map_pose() is not None)

    def sensor_issue(self):
        return sensor_error(time.monotonic(), self.frame_time, self.rgb_time,
                            self.depth_time, self.scan_time, self.clearance)

    # 3. 제어 타이머가 매 0.05초마다 상태에 맞는 동작 하나를 고른다.
    def control_callback(self):
        if self.closing and not self.shutdown_started:
            self.shutdown_started = True
            self._finish('종료')

        now = time.monotonic()
        stale = now - self.frame_time > SIGHTING_TIMEOUT_S
        if self.state in (SEARCH, FOLLOW, PAUSE):
            if self.dummy and not self.dummy.ready():
                self._finish('더미 위치 또는 비용지도 연결 확인 실패 · 정지')
                return
            if now - self.scan_time > SENSOR_TIMEOUT_S or self.clearance is None:
                self._finish(self.sensor_issue() + ' · 정지(IDLE)')
                return
            if not self.navigation_ready():
                self._finish('Nav2·비용지도 또는 위치 TF 끊김 · 정지(IDLE)')
                return
            if stale and self.state != PAUSE:
                self.pause_video(now)

        # 정지한 뒤에도 취소한 액션이 실제로 끝났는지 확인해야 한다.
        if self.planner:
            try:
                error = self.planner.poll()
            except Exception as exc:
                self._finish(f'Nav2 응답 오류 · 주행 종료 확인 필요 · {exc}')
                return
            if error:
                self._finish(error)
                return

        # 영상이 돌아왔어도 취소 중이면 기존 목표가 살아 있을 수 있다. 두 조건을 모두 확인한 후 재개한다.
        cancelling = self.planner is not None and self.planner.cancelling
        if self.state == PAUSE:
            self._turn(0.)
            # 취소 결과가 늦어져도 2초 제한은 계속 적용한다.
            if now - self.pause_time >= PAUSE_LIMIT_S:
                restart = '' if self.handoff else ' · 회복 후 start 필요'
                self._finish('영상 또는 주행 취소 대기 2초 초과 · 정지(IDLE)' + restart)
            elif not stale and self.frame_time > self.pause_time and not cancelling:
                self.resume_video(now)
            return

        if cancelling:
            self._turn(0.)
        elif self.state == IDLE:
            # 접근 노드가 운전할 때 0을 계속 발행하면 주행을 방해한다.
            if self.stop_count > 0:
                self.stop_count -= 1
                self._turn(0.)
        elif self.state == UNDOCK:
            self._undock_step()
        elif self.frame_time < self.search_start:
            self._turn(0.)
        elif self.state == SEARCH:
            self._search_step()
        elif self.state == FOLLOW:
            self._follow_step()

    # 영상 지연은 표적이 사라졌다는 증거가 아니다. 회전 탐색을 시작하지 않고 움직임과 목표를 멈춘다.
    def pause_video(self, now):
        self.previous_state = self.state
        self.state = PAUSE
        self.pause_time = now
        self.route_state = PAUSE
        self._turn(0.)
        if self.planner:
            self.planner.reset()
        self.get_logger().warn(f'{self.sensor_issue() or "영상 지연"} · PAUSE, 자동 회복 대기')

    # 회복 첫 영상은 연결 확인에 쓰고 그 이후의 새 관측으로 다시 판단한다.
    def resume_video(self, now):
        # PAUSE 동안 들어온 프레임은 영상 복구 판단에만 쓰고 이전 목표는 폐기한다.
        self.tracker.clear()
        self.search_start = now
        self.route_state = 'RECHECK'
        self.state = self.previous_state
        self.get_logger().info('영상 회복 · 새 영상에서 RC카 재확인 중')

    # 통합 실행의 언도킹은 approach.py가 맡는다. 여기서는 수동 시작 때만 요청한다.
    def _undock_step(self):
        if (time.monotonic() - self.frame_time > SIGHTING_TIMEOUT_S
                or time.monotonic() - self.scan_time > SENSOR_TIMEOUT_S
                or self.clearance is None):
            self._finish('센서 수신 상태를 확인하세요. 언도킹 취소 요청')
        elif not self.navigation_ready():
            self._finish('Nav2 경로 서버·비용지도 또는 위치 TF 끊김 · 정지(IDLE)')
        elif self.docked is None or (self.docked and not self.undock_client.server_is_ready()):
            self._finish('언도킹 서버 또는 로봇 연결을 확인하세요.')
        elif not self.docked and self.undock_goal is None:
            self._start_search()
        elif self.undock_goal is None:
            self.get_logger().info('언도킹합니다.')
            self.undock_goal = _PendingGoal(self.undock_client, self.undocked_callback)

    def undocked_callback(self, status):
        """언도킹이 끝나면 불린다."""
        self.undock_goal = None
        if self.state != UNDOCK:
            return      # 그 사이에 stop을 받았다
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._start_search()
        else:
            self._finish('언도킹에 실패했습니다.')

    # 유실 직전의 관측을 새 탐색의 성공으로 오해하지 않도록 탐색 시작 시각을 새로 잡는다.
    def _start_search(self):
        self.search_start = time.monotonic()
        self.tracker.clear()
        self.state = SEARCH
        # 처음 시작하거나 차를 놓쳐 재탐색할 때마다 0바퀴부터 다시 센다.
        self.searched_angle = 0.0
        self.get_logger().info(f'{self.target_class}를 찾는 중입니다.')

    # 회전 한도는 명령으로 누적한 양이다. 미끄러짐이 있으면 실제 바퀴가 만든 회전량과 다를 수 있다.
    def _search_step(self):
        """제자리에서 돌며 찾는다. 보이면 그쪽을 바라보며 확인한다."""
        target = self.tracker.current_target()
        if target is not None and target.time >= self.search_start:
            if target.hits >= MIN_HITS:
                self.state = FOLLOW
                self.get_logger().info(f'{self.target_class} 발견! 쫓아갑니다.')
            # 확인하는 동안에는 전진하지 않고 방향만 맞춘다.
            self._turn(self.turn_speed(target.bearing))
            # 탐색에서 추종으로 바뀌는 순간에는 회전을 멈춰 다음 주기의 Nav2와 겹치지 않게 한다.
            if self.state == FOLLOW:
                self._turn(0.)
            return
        # 한 바퀴는 2π 라디안이다. 실제 회전각은 바닥 상태 등에 따라 달라질 수 있다.
        # 속도 명령 × 제어 주기를 누적하므로 도중에 속도를 바꿔도 이전 회전량을 유지한다.
        if self.searched_angle >= self.search_turns * math.tau:
            self._finish(f'{self.search_turns:g}바퀴 탐색 한도 도달 · {self.target_class} 미발견')
            return
        self.searched_angle += self.search_turn_speed * CONTROL_PERIOD_S
        self._turn(self.search_direction * self.search_turn_speed)

    def turn_speed(self, bearing):
        # 작은 방향 오차는 무시하고 큰 오차도 설정한 최대 회전 속도 안으로 제한한다.
        if not math.isfinite(bearing) or abs(bearing) <= TURN_DEADBAND_RAD:
            return 0.
        return max(-self.max_turn_speed, min(self.max_turn_speed, TURN_GAIN * bearing))

    def turn_only(self):
        # 수동 turn 실습에서도 추종 대상을 잃으면 마지막으로 본 방향부터 다시 찾는다.
        if self.tracker.lost(self.search_start):
            self.get_logger().warn(f'{self.target_class}를 놓쳤습니다.')
            self._turn(0.0)
            self._start_search()
            return
        target = self.tracker.current_target()
        if target is None or target.hits < MIN_HITS or target.time < self.search_start:
            self._turn(0.0)
            return
        # 마지막으로 본 쪽을 기억해 두었다가, 놓치면 그쪽부터 찾는다.
        self.search_direction = 1.0 if target.bearing >= 0.0 else -1.0

        clearance = self.clearance
        if time.monotonic() - self.scan_time > SENSOR_TIMEOUT_S:
            clearance = None
            self.get_logger().warn('라이다 데이터가 없어 전진하지 않습니다.',
                                   throttle_duration_sec=3.0)
        turn = self.turn_speed(target.bearing)
        self._turn(turn)

        distance = '측정 불가' if target.distance is None else f'{target.distance:.2f} m'
        # turn 실습에서는 회전만 한다. 앞쪽 50 cm 안의 물체는 로그에도 표시한다.
        near = clearance is not None and clearance < 0.50
        blocked = ' (앞에 장애물!)' if near else ''
        self.get_logger().info(
            f'거리 {distance}, 방향 {math.degrees(target.bearing):+.0f}도, '
            f'속도 0.00 m/s{blocked}', throttle_duration_sec=1.0)

    # 이 함수의 세 갈래를 따라가자. 관측 불량이면 목표 취소, 너무 가까우면 방향만 정렬, 멀면 Nav2 목표 갱신이다.
    def _follow_step(self):
        if self.planner is None:
            return self.turn_only()
        target = self.tracker.current_target()
        if (target is None or target.hits < MIN_HITS or target.time < self.search_start
                or target.distance is None or not math.isfinite(target.distance)
                or not math.isfinite(target.bearing)):
            self.route_state = 'LOST'
            self.planner.reset()
            self._turn(0.)
            if self.tracker.lost(self.search_start) and not self.planner.busy():
                self._start_search()
            return

        self.search_direction = 1.0 if target.bearing >= 0 else -1.0
        # 목표 0.80 m에 허용 폭 0.05 m를 더한다. 가까워진 차를 피해 자동 후진하는 제어는 없다.
        if target.distance <= self.standoff + DISTANCE_DEADBAND_M:
            self.route_state = 'HOLD'
            self.planner.reset()
            if self.planner.busy():
                return
            self._turn(self.turn_speed(target.bearing))
            return

        pose = self.tracker.map_pose()
        if pose is None:
            self._finish('map 위치 확인 실패')
            return
        robot, yaw = pose
        # 원본 촬영 시각의 카메라 → odom → 현재 base_link 결과를 map 좌표로 바꾼다.
        # 지도에서 차를 향한 각도는 로봇의 yaw에 로봇 기준 방위각을 더한 값이다.
        theta = yaw + target.bearing
        car = robot + target.distance * np.array([math.cos(theta), math.sin(theta)])
        # 앞서 직접 회전했다면 한 번 정지하고 이후 주행은 Nav2에 맡긴다.
        if self.command != (0., 0.):
            self._turn(0.)
        try:
            self.planner.update(robot, car, self.standoff)
        except Exception as error:
            self._finish(f'Nav2 목표 전송 실패 · {error}')
            return
        self.route_state = 'NAVIGATING' if self.planner.busy() else 'WAIT'

    def _turn(self, turn):
        # 직접 명령은 제자리 회전 또는 정지만 허용한다. 전진 속도는 Nav2가 결정한다.
        if self.cmd_pub is None:
            return
        if self.closing or not math.isfinite(turn):
            turn = 0.
        self.command = (0., turn)
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.angular.z = float(turn)
        self.cmd_pub.publish(msg)

    # 상태를 종료하고 정지 명령을 처리한다. 현장에서는 바퀴가 실제로 멈췄는지도 확인한다.
    def _finish(self, reason):
        """로봇을 멈추고 대기 상태로 돌아간다."""
        if self.planner:
            self.planner.reset()
        if self.handoff:
            self.handoff_stopped = True
            if not self.closing:
                reason += ' 다시 시도할 때는 handoff 노드를 재실행하세요.'
            if self.state == IDLE:
                self.get_logger().warn(reason)
                return
        self.state = IDLE
        self.stop_count = 10
        self._turn(0.0)
        if self.undock_goal is not None:
            self.undock_goal.cancel_goal_async()
        self.get_logger().warn(reason)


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


# 인식과 제어 콜백을 따로 처리할 수 있도록 실행기를 구성한다. 실제 처리 FPS는 타이머 설정과 다를 수 있다.
def main():
    args = sys.argv + ['--ros-args', '-r', '__node:=follow_rccar_v3_7']
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    executor = MultiThreadedExecutor(num_threads=3)
    title = 'RCcar V3.7 | NavigateToPose | Q / ESC'
    node = None
    try:
        node = NavFollower()
        executor.add_node(node)
        if node.show:
            cv2.namedWindow(title, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(title, 1120, 480)
            waiting = np.zeros((480, 1120, 3), np.uint8)
            cv2.putText(waiting, 'Waiting for RGB + compressedDepth ...', (35, 240),
                        0, 1, (0, 220, 255), 2)
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.02)
            if node.show:
                fresh = node.view is not None and time.monotonic() - node.frame_time < 1.
                cv2.imshow(title, node.view if fresh else waiting)
                if (cv2.waitKey(1) & 255 in (27, ord('q'), ord('Q'))
                        or cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        if node and rclpy.ok() and node.cmd_pub is not None:
            node.closing = True
            # 타이머가 취소 결과를 처리할 때까지 executor를 유지한다.
            end = time.monotonic() + 0.6
            while time.monotonic() < end or (node.planner and node.planner.busy()):
                executor.spin_once(timeout_sec=0.02)
                if time.monotonic() > end + 5.:
                    node.get_logger().error('Nav2 종료 미확인! 로봇 정지 확인 및 RViz Cancel 필요')
                    break
        if node:
            # 정지와 목표 취소가 끝난 뒤 새 타이머 호출을 막고 실행 중인 콜백을 정리한다.
            for timer in node.timers:
                timer.cancel()
            executor.remove_node(node)
            # 이미 예약된 작업이 실행기의 알림 객체를 쓰는 동안 한 제어 주기만 더 기다린다.
            if rclpy.ok():
                executor.spin_once(timeout_sec=CONTROL_PERIOD_S)
        executor.shutdown()
        if node:
            node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
