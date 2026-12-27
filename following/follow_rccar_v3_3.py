#!/usr/bin/env python3
# V3.4가 상속하는 Nav2 추종 구현이다. 위치 기억은 V3.1, 압축 영상 복원은 V3.2의 함수를 사용한다.
"""V3.3 · OAK-D 추종 + Nav2 우회 경로. V3.1의 탐색·언도킹·정지 동작을 공유한다.

Localization과 Nav2를 먼저 준비한다. 다른 주행 목표나 추종 노드와 동시에 실행하지 않는다.
검출 확인: python3 following/follow_rccar_v3_3.py --ros-args -r __ns:=/robot3
추종 대기: 위 명령 끝에 -p stage:=follow -p aligned:=true -p search_turns:=3 추가
주행 속도는 외부 Nav2 설정을 따른다. max_speed는 Nav2 속도 제한이 아니다.
실제 주행은 follow_event start를 받으면 시작한다. stop, Q, Ctrl+C로 정지한다.
"""
import math
import signal
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage
from tf2_ros import TransformException

import follow_rccar_v3_1 as base
from follow_rccar_v3_2 import decode_depth, sensor_error
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from nav2_route_v3_2 import Costmap, approaches

UPDATE_PERIOD = 0.5   # 초
CAR_MOVEMENT = 0.20   # m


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


# 부모가 만든 동기화 필터에 압축 깊이 입력을 연결한다. depth_callback에서 signalMessage로 필터에 넘긴다.
class NavFollower(base.FollowRccarTf):
    def __init__(self):
        super().__init__()
        self.shutdown_started = False
        self.rgb_time = self.depth_time = -math.inf
        # V3.1의 동기화 필터는 유지하고 입력만 압축 메시지로 교체한다.
        self.destroy_subscription(self.depth_sub.sub)
        self.create_subscription(CompressedImage, 'oakd/stereo/image_raw/compressedDepth',
                                 self.depth_callback, qos_profile_sensor_data)
        self.rgb_sub.registerCallback(self.rgb_callback)
        self.planner = NavGoals(self) if self.stage in ('follow', 'handoff') else None
        self.route_state = 'WAIT'
        self.get_logger().info('V3.3 · RGB compressed + compressedDepth · NavigateToPose 추종 · 주행 속도는 Nav2 설정 적용')

    def log_settings(self):
        self.get_logger().info(f'유지 거리 {self.standoff} m · 탐색 {self.search_turns:g}바퀴 '
                               f'{self.search_turn_speed} rad/s · 주행 속도는 Nav2 설정 적용')

    def age(self, header):
        return abs((self.get_clock().now() - Time.from_msg(header.stamp)).nanoseconds / 1e9)

    def rgb_callback(self, msg):
        self.rgb_time = time.monotonic() - self.age(msg.header)

    def depth_callback(self, msg):
        self.depth_time = time.monotonic() - self.age(msg.header)
        self.depth_sub.signalMessage(msg)

    # 늦은 두 영상 중 더 오래된 쪽을 기준으로 판단한다. 두 메시지가 같은 광학 좌표계를 가리키는지도 검사한다.
    def _on_frame(self, rgb, depth):
        # 시간 동기화 외에 광학 프레임, 촬영 시각, 압축 형식도 검증한다.
        received = time.monotonic()
        age = max(self.age(rgb.header), self.age(depth.header))
        if age > base.SIGHTING_TIMEOUT_S:
            return
        if not rgb.header.frame_id or depth.header.frame_id != rgb.header.frame_id:
            self.get_logger().warn('RGB와 Depth 광학 프레임 불일치', throttle_duration_sec=2.)
            return
        try:
            image = self.bridge.cv2_to_imgmsg(decode_depth(depth), encoding='16UC1')
        except (ValueError, cv2.error) as error:
            self.get_logger().warn(f'Depth 오류 · {error}', throttle_duration_sec=2.)
            return
        image.header = depth.header
        # V3.5는 V3.1의 _detect, V3.6은 _detect_v36에서 픽셀과 깊이를 3차원 점으로 바꾼다.
        # 아래 시간은 관측의 유효 기간을 판단할 때 쓴다. TF 조회에는 RGB 메시지의 stamp를 쓴다.
        self.frame = (rgb, image, received - age)

    def _on_scan(self, msg):
        super()._on_scan(msg)
        self.scan_time -= self.age(msg.header)

    # 지도에서 로봇의 x, y와 방향 yaw를 얻는다. 이를 로봇이 본 상대 거리·각도와 합쳐 차량의 map 위치를 계산한다.
    def map_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        p, q = tf.transform.translation, tf.transform.rotation
        if not 0.99 <= math.hypot(q.x, q.y, q.z, q.w) <= 1.01:
            return None
        xy = np.array([p.x, p.y])
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        if self.age(tf.header) > 0.65 or not np.isfinite(xy).all() or not math.isfinite(yaw):
            return None
        return xy, yaw

    def navigation_ready(self):
        return self.planner is None or (self.planner.ready() and self.map_pose() is not None)

    def sensor_issue(self):
        return sensor_error(time.monotonic(), self.frame_time, self.rgb_time,
                            self.depth_time, self.scan_time, self.clearance)

    def _on_event(self, msg):
        if (msg.data.strip().lower() == 'start' and self.state == base.IDLE
                and self.stage in ('turn', 'follow')):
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
        super()._on_event(msg)

    # 인식이 준비돼도 주행 서버가 없거나 이전 목표가 남아 있으면 접근 노드에 대기를 알린다.
    def handoff_status(self):
        status = super().handoff_status()
        if status in ('ready', 'detected') and (not self.navigation_ready() or self.planner.busy()):
            return 'waiting'
        return status

    def _finish(self, reason):
        if self.planner:
            self.planner.reset()
        super()._finish(reason)

    def _control(self):
        # 종료 처리도 주행 타이머에서 직렬화해 마지막 목표 전송과 겹치지 않게 한다.
        if self.closing and not self.shutdown_started:
            self.shutdown_started = True
            self._finish('종료')
        if self.planner:
            try:
                error = self.planner.poll()
            except Exception as exc:
                self._finish(f'Nav2 응답 오류 · 주행 종료 확인 필요 · {exc}')
                return
            if error:
                self._finish(error)
                return
            if self.planner.cancelling:
                # 센서 중단, stop, 유실 모두 종료를 확인할 때까지 회전 금지
                self._drive(0., 0.)
                return
        if self.state != base.IDLE:
            reason = self.sensor_issue()
            if reason:
                self._finish(reason + ' · 정지(IDLE)' + ('' if self.handoff else ', 회복 후 start 필요'))
                return
            if not self.navigation_ready():
                self._finish('Nav2 경로 서버·비용지도 또는 위치 TF 끊김 · 정지(IDLE)')
                return
        super()._control()

    def _search_step(self):
        super()._search_step()
        if self.state == base.FOLLOW:
            self._drive(0., 0.)

    # 이 함수의 세 갈래를 따라가자. 관측 불량이면 목표 취소, 너무 가까우면 방향만 정렬, 멀면 Nav2 목표 갱신이다.
    def _follow_step(self):
        # turn 실습은 V3.1처럼 전진 없이 방향만 맞춘다.
        if self.planner is None:
            return super()._follow_step()
        target = self._current_target()
        if (target is None or target.hits < base.MIN_HITS or target.time < self.search_start
                or target.distance is None or not math.isfinite(target.distance)
                or not math.isfinite(target.bearing)):
            self.route_state = 'LOST'
            self.planner.reset()
            self._drive(0., 0.)
            if self._is_lost() and not self.planner.busy():
                self._start_search()
            return

        self.search_direction = 1.0 if target.bearing >= 0 else -1.0
        # 목표 0.80 m에 허용 폭 0.05 m를 더한다. 가까워진 차를 피해 자동 후진하는 제어는 없다.
        if target.distance <= self.standoff + base.DISTANCE_DEADBAND_M:
            self.route_state = 'HOLD'
            self.planner.reset()
            if self.planner.busy():
                return
            _, turn = base.follow_speed(None, target.bearing, self.standoff, 0., None,
                                        self.max_turn_speed)
            self._drive(0., turn)
            return

        pose = self.map_pose()
        if pose is None:
            self._finish('map 위치 확인 실패')
            return
        robot, yaw = pose
        # 원본 촬영 시각의 카메라 → odom → 현재 base_link 결과를 map 좌표로 바꾼다.
        # 지도에서 차를 향한 각도는 로봇의 yaw에 로봇 기준 방위각을 더한 값이다.
        theta = yaw + target.bearing
        car = robot + target.distance * np.array([math.cos(theta), math.sin(theta)])
        if self.command != (0., 0.):
            self._drive(0., 0.)
        try:
            self.planner.update(robot, car, self.standoff)
        except Exception as error:
            self._finish(f'Nav2 목표 전송 실패 · {error}')
            return
        self.route_state = 'NAVIGATING' if self.planner.busy() else 'WAIT'
        # 이 구간에서는 cmd_vel을 발행하지 않는다.

    def _detect(self):
        previous = self.view
        super()._detect()
        if self.view is not previous and self.view is not None and self.state == base.FOLLOW:
            cv2.putText(self.view, 'Nav2 ' + self.route_state, (8, 50), 0, 0.65, (0, 255, 255), 2)


def main():
    args = sys.argv + ['--ros-args', '-r', '__node:=follow_rccar_v3_3']
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    executor = MultiThreadedExecutor(num_threads=3)
    title = 'RCcar V3.3 | NavigateToPose | Q / ESC'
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
        executor.shutdown()
        if node:
            node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
