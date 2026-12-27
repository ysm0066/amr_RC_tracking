"""05 · 시작 신호 → 필요 시 언도킹 → 탐색 → 정렬 → 거리 유지. 실제 주행 단계.

먼저 03에서 정렬을 확인하고 04에서 방향과 거리를 점검한다.
다른 주행 노드를 종료하고 aligned:=true를 지정해야 start가 동작한다.
"""
import math
import time

from action_msgs.msg import GoalStatus
import cv2
from geometry_msgs.msg import TwistStamped
from irobot_create_msgs.action import Undock
from irobot_create_msgs.msg import DockStatus
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from camera import run
from motion import LIMITS, TargetLock, clearance, follow_speed, validate_callback
from target_tf import TargetTracker


class FollowRccar(TargetTracker):
    def __init__(self):
        super().__init__('rccar_follow_v1')
        self.aligned = self.declare_parameter(
            'aligned', False, ParameterDescriptor(read_only=True)).value
        self.add_on_set_parameters_callback(validate_callback)
        for name, (default, _, _) in LIMITS.items():
            self.declare_parameter(name, default)

        self.state = 'IDLE'
        self.closing = False
        self.docked = self.front = None
        self.dock_time = self.scan_time = -math.inf
        self.pending = False
        self.goal = None
        self.stop_count = 0
        self.lock = TargetLock()
        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel', 1)
        self.undock = ActionClient(self, Undock, 'undock')
        self.create_subscription(DockStatus, 'dock_status', self.dock_callback, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.scan_callback, qos_profile_sensor_data)
        self.create_subscription(String, 'follow_event', self.event_callback, 10)
        self.create_timer(0.05, self.control_callback)  # 추론과 독립적으로 초당 20회 점검
        self.get_logger().info('follow_event start 대기 · stop으로 정지')

    def process_frame(self, image, header, depth, info):
        view, targets = super().process_frame(image, header, depth, info)
        cv2.putText(view, f'{self.state}  ID {self.lock.track_id}', (12, 30), 0, 0.8,
                    (0, 255, 255), 2)
        return view, targets

    def dock_callback(self, msg):
        self.docked = msg.is_docked
        self.dock_time = time.monotonic()

    def scan_callback(self, msg):
        self.front = clearance(msg)
        self.scan_time = time.monotonic()
        if abs(self.age(msg.header.stamp)) > 1.0:
            self.front = None

    def age(self, stamp):
        return (self.get_clock().now() - Time.from_msg(stamp)).nanoseconds / 1e9

    def ready(self, frame):
        # ROS 촬영 시각과 PC 수신 시각을 모두 확인해 지연된 영상으로 움직이지 않는다.
        now = time.monotonic()
        return (self.aligned is True and self.docked is not None and now - self.dock_time < 3
                and self.front is not None and now - self.scan_time < 1
                and frame is not None and now - frame.received < 0.4
                and abs(self.age(frame.stamp)) < 0.4 and abs(self.age(frame.depth_stamp)) < 0.4)

    def event_callback(self, msg):
        event = msg.data.strip().lower()
        if event == 'stop':
            self.stop('사용자 정지')
        elif event == 'start' and not self.closing and self.state == 'IDLE' and not self.pending:
            if not self.ready(self.observation):
                self.get_logger().warn('aligned, RGB/Depth, TF, scan, dock_status 확인 필요')
                return
            if not self.docked:
                self.begin_search()
            elif self.undock.server_is_ready():
                self.state = 'UNDOCK'
                self.pending = True
                self.undock_time = time.monotonic()
                future = self.undock.send_goal_async(Undock.Goal())
                future.add_done_callback(self.goal_callback)
            else:
                self.get_logger().warn('언도킹 서버 연결 확인 필요')

    def goal_callback(self, future):
        self.goal = future.result()
        if not self.goal.accepted:
            self.pending = False
            self.goal = None
            self.stop('언도킹 요청 거절')
            return
        self.goal.get_result_async().add_done_callback(self.result_callback)
        if self.state != 'UNDOCK':  # 승인 응답을 기다리는 사이 stop이 들어온 경우
            self.goal.cancel_goal_async()

    def result_callback(self, future):
        self.goal = None
        self.pending = False
        if self.state == 'UNDOCK':
            if future.result().status == GoalStatus.STATUS_SUCCEEDED:
                self.begin_search()
            else:
                self.stop('언도킹 실패')

    def begin_search(self):
        self.state = 'SEARCH'
        self.lock = TargetLock()
        self.started = time.monotonic()
        self.last_stamp = -1
        self.search_angle = 0.0
        self.position = None
        self.get_logger().info('탐색 시작 · 같은 ID를 3회 확인한 뒤 추종')

    def control_callback(self):
        if self.state == 'IDLE':
            if self.stop_count > 0:
                self.drive()
                self.stop_count -= 1
            return
        frame = self.observation
        if not self.ready(frame):
            self.stop('센서 또는 영상 처리 이상')
            return
        if self.state == 'UNDOCK':
            if time.monotonic() - self.undock_time > 30:
                self.stop('언도킹 시간 초과')
            return

        if self.docked or frame.received < self.started:
            self.drive()
            return
        # 같은 영상을 제어 타이머가 여러 번 읽어도 감지 횟수는 한 번만 올린다.
        stamp_ns = Time.from_msg(frame.stamp).nanoseconds
        if stamp_ns < self.last_stamp:
            self.stop('영상 시각 역행')
            return
        if stamp_ns != self.last_stamp:
            self.position = self.lock.update(frame.targets, frame.received)
            self.last_stamp = stamp_ns

        # 차가 보이는데 거리를 모르면 정지한다. 놓친 경우에만 마지막 방향부터 탐색한다.
        if self.position is None:
            if frame.targets or self.lock.track_id is not None or self.front <= 0.45:
                self.state = 'WAIT'
                self.drive()
            else:
                self.state = 'SEARCH'
                speed = self.get_parameter('search_turn_speed').value
                self.search_angle += speed * 0.05
                if self.search_angle > 2.5 * math.pi:
                    self.stop('탐색 종료')
                else:
                    self.drive(0.0, self.lock.direction * speed)
            return

        self.search_angle = 0.0
        speed, turn = follow_speed(*self.position, self.front,
                                   self.get_parameter('standoff').value,
                                   self.get_parameter('max_speed').value,
                                   self.get_parameter('max_turn_speed').value)
        self.state = 'FOLLOW' if speed else ('ALIGN' if turn else 'HOLD')
        self.drive(speed, turn)

    def drive(self, speed=0.0, turn=0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(speed)
        msg.twist.angular.z = float(turn)
        self.cmd_pub.publish(msg)

    def stop(self, reason):
        self.state = 'IDLE'
        self.stop_count = 5
        self.drive()
        if self.goal is not None:
            self.goal.cancel_goal_async()
        self.get_logger().info(reason)

    def close(self):
        # 종료 직전에는 새 start를 막고, 언도킹 취소 응답과 정지 신호를 처리한다.
        self.closing = True
        if rclpy.ok() and (self.state != 'IDLE' or self.pending or self.stop_count):
            self.stop('종료')
            end = time.monotonic() + 0.5
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.02)
        super().close()


def main():
    run(FollowRccar)


if __name__ == '__main__':
    main()
