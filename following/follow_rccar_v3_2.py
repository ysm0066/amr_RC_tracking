#!/usr/bin/env python3
# V3.5를 읽을 때는 decode_depth와 sensor_error가 핵심이다. V3.3에서 이 두 함수만 가져온다.
"""V3.2 · OAK-D 추종 + Nav2 우회 경로. V3.1의 탐색·언도킹·정지 동작을 공유한다.

Localization과 Nav2를 먼저 준비한다. 다른 주행 목표나 추종 노드와 동시에 실행하지 않는다.
검출 확인: python3 following/follow_rccar_v3_2.py --ros-args -r __ns:=/robot3
추종 대기: 위 명령 끝에 -p stage:=follow -p aligned:=true -p search_turns:=3 추가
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
from nav2_route_v3_2 import RoutePlanner


# 압축 바이트에서 PNG를 복원한다. 8비트로 읽으면 1000 mm 같은 값이 손실되므로 16비트 단일 채널인지 확인한다.
def decode_depth(msg):
    # OAK-D의 compressedDepth PNG에는 12바이트 전송 헤더가 붙을 수 있다.
    encoding, _, codec = msg.format.partition(';')
    if encoding.strip() != '16UC1' or codec.split() not in (
            ['compressedDepth'], ['compressedDepth', 'png']):
        raise ValueError(f'16UC1 compressedDepth PNG 필요 · {msg.format}')
    start = bytes(msg.data[:20]).find(b'\x89PNG\r\n\x1a\n')
    if start not in (0, 12):
        raise ValueError('Depth PNG 헤더 오류')
    depth = cv2.imdecode(np.frombuffer(msg.data, np.uint8, offset=start), cv2.IMREAD_UNCHANGED)
    if depth is None or depth.dtype != np.uint16 or depth.ndim != 2:
        raise ValueError('16비트 깊이 복원 실패')
    if not np.any((depth > 200) & (depth < 5000)):
        raise ValueError('유효한 깊이 없음')
    return depth


# 동기화와 좌표계 검사는 앞선 영상 처리 단계에서 한다. 여기서는 처리 영상과 개별 입력의 지연을 구별한다.
def sensor_error(now, frame, rgb, depth, scan, clearance):
    # 실패 원인을 분리한다. 벽이 가까울 때는 유효한 거리값이 있으므로 여기에 해당하지 않는다.
    if now - scan > base.SENSOR_TIMEOUT_S:
        return f'라이다 scan 지연 {now-scan:.2f}초'
    if clearance is None:
        return '전방 라이다 유효값 없음'
    if now - frame > base.SIGHTING_TIMEOUT_S:
        if now - rgb > base.SIGHTING_TIMEOUT_S:
            return f'RGB 지연 {now-rgb:.2f}초'
        if now - depth > base.SIGHTING_TIMEOUT_S:
            return f'압축 Depth 지연 {now-depth:.2f}초'
        return f'RGB-D 동기화·복원·추론 결과 지연 {now-frame:.2f}초'
    return ''


# 아래 NavFollower는 V3.2 단독 실행용이다. V3.3은 이 클래스 대신 V3.1의 FollowRccarTf를 직접 상속한다.
class NavFollower(base.FollowRccarTf):
    def __init__(self):
        super().__init__()
        self.rgb_time = self.depth_time = -math.inf
        # V3.1의 동기화 필터는 유지하고 입력만 압축 메시지로 교체한다.
        self.destroy_subscription(self.depth_sub.sub)
        self.create_subscription(CompressedImage, 'oakd/stereo/image_raw/compressedDepth',
                                 self.depth_callback, qos_profile_sensor_data)
        self.rgb_sub.registerCallback(self.rgb_callback)
        self.planner = RoutePlanner(self) if self.stage in ('follow', 'handoff') else None
        self.route_state = 'WAIT'
        self.get_logger().info('V3.2 · RGB compressed + compressedDepth · Nav2 경로 기반 추종')

    def age(self, header):
        return abs((self.get_clock().now() - Time.from_msg(header.stamp)).nanoseconds / 1e9)

    def rgb_callback(self, msg):
        self.rgb_time = time.monotonic() - self.age(msg.header)

    def depth_callback(self, msg):
        self.depth_time = time.monotonic() - self.age(msg.header)
        self.depth_sub.signalMessage(msg)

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
        # 부모의 _detect()가 CameraInfo와 크기를 확인하고 원본 시각으로 3D 역투영한다.
        self.frame = (rgb, image, received - age)

    def _on_scan(self, msg):
        super()._on_scan(msg)
        self.scan_time -= self.age(msg.header)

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
            reason = self.sensor_issue()
            if reason:
                self.get_logger().warn('시작 보류 · ' + reason)
                return
            if not self.navigation_ready():
                self.get_logger().warn('시작 보류 · map → base_link, global_costmap, Nav2 planner 확인')
                return
        super()._on_event(msg)

    def handoff_status(self):
        status = super().handoff_status()
        if status in ('ready', 'detected') and not self.navigation_ready():
            return 'waiting'
        return status

    def _finish(self, reason):
        if self.planner:
            self.planner.reset()
        super()._finish(reason)

    def _control(self):
        if self.state != base.IDLE:
            reason = self.sensor_issue()
            if reason:
                self._finish(reason + ' · 정지(IDLE)' + ('' if self.handoff else ', 회복 후 start 필요'))
                return
            if not self.navigation_ready():
                self._finish('Nav2 경로 서버·비용지도 또는 위치 TF 끊김 · 정지(IDLE)')
                return
        super()._control()

    # 이전 방식은 경로 위의 중간점을 따라가는 제어를 직접 계산한다. V3.3의 NavigateToPose 방식과 비교할 부분이다.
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
            if self._is_lost():
                self._start_search()
            return

        self.search_direction = 1.0 if target.bearing >= 0 else -1.0
        if target.distance <= self.standoff + base.DISTANCE_DEADBAND_M:
            self.route_state = 'HOLD'
            self.planner.reset()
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
        theta = yaw + target.bearing
        car = robot + target.distance * np.array([math.cos(theta), math.sin(theta)])
        try:
            point = self.planner.next_point(robot, car, self.standoff)
        except Exception as error:
            self._finish(f'경로 요청 실패 · {error}')
            return
        if point is None:
            self.route_state = 'WAIT_PATH'
            self._drive(0., 0.)
            return

        # 차를 향해 바로 전진하지 않고 Nav2 경로 앞쪽 점을 향해 회전한다.
        dx, dy = point - robot
        angle = math.remainder(math.atan2(dy, dx) - yaw, math.tau)
        speed, turn = base.follow_speed(target.distance, angle, self.standoff,
                                        min(self.max_speed, math.hypot(dx, dy)),
                                        self.clearance, self.max_turn_speed)
        self.route_state = 'PATH' if speed else 'TURN_OR_BLOCKED'
        self._drive(speed, turn)
        self.get_logger().info(f'{self.route_state} · 차 {target.distance:.2f} m · '
                               f'전방 {self.clearance:.2f} m · {speed:.2f} m/s',
                               throttle_duration_sec=1.)

    def _detect(self):
        previous = self.view
        super()._detect()
        if self.view is not previous and self.view is not None and self.state == base.FOLLOW:
            cv2.putText(self.view, 'Nav2 ' + self.route_state, (8, 50), 0, 0.65, (0, 255, 255), 2)


def main():
    args = sys.argv + ['--ros-args', '-r', '__node:=follow_rccar_v3_2']
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    executor = MultiThreadedExecutor(num_threads=3)
    title = 'RCcar V3.2 | Nav2 path | Q / ESC'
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
            node._finish('종료')
            end = time.monotonic() + 0.5
            while time.monotonic() < end:
                executor.spin_once(timeout_sec=0.02)
        executor.shutdown()
        if node:
            node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
