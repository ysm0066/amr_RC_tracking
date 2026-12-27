#!/usr/bin/env python3
"""V3.6 · V3.4 제어를 상속하고 두 카메라의 고정 더미를 통합한다."""
import math
import signal
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions

import follow_rccar_v3_1 as base
from fixed_dummy import FixedDummy
from geometry_msgs.msg import PointStamped
from follow_rccar_v3_1 import (
    FIXED_FRAME, FOLLOW, IDLE, SEARCH, SIGHTING_TIMEOUT_S, median_depth_m, transform_xy,
)
from follow_rccar_v3_4 import NavFollower as NavFollowerV34, PAUSE


# 실행 순서 · main → NavFollower 초기화 → 영상 처리와 제어 타이머 반복
# 영상 처리 · V3.3 _on_frame → 여기의 _detect → _detect_v36 → V3.1 _remember
# 제어 · 여기의 _control → V3.4 지연 검사 → 추종 중에는 V3.3 _follow_step
class NavFollower(NavFollowerV34):
    def __init__(self):
        # 부모 초기화 중 _run_yolo가 한 번 호출된다.
        self.dummy_id = None
        super().__init__()
        self.dummy_fault = False
        if self.declare_parameter('dummy_avoidance', False).value:
            if not self.aligned or not hasattr(self, '_camera_to_odom'):
                raise ValueError('더미 회피는 TF 추종 노드와 정렬된 RGB-D가 필요합니다.')
            self.dummy_id = next((i for i, name in self.model.names.items()
                                  if name.lower() == 'dummy'), None)
            if self.dummy_id is None:
                raise ValueError('모델에 dummy 클래스가 없습니다.')
            self.dummy_pub = self.create_publisher(PointStamped, 'dummy_obstacle', 10)
            # 두 카메라 중 먼저 채택한 한 점을 FixedDummy가 map 좌표로 계속 발행한다.
            self.fixed_dummy = FixedDummy(self)

    # 더미 옵션이 켜진 경우에만 전역·지역 비용지도 양쪽의 구독을 확인한다. 연결돼도 장애물이 맞는 곳에 찍혔는지는 별도 확인한다.
    def dummy_ready(self):
        if getattr(self, 'dummy_id', None) is None:
            return True
        if self.dummy_fault:
            return False
        namespace = self.get_namespace().rstrip('/')
        topic = 'dummy_obstacle/fixed' if hasattr(self, 'fixed_dummy') else 'dummy_obstacle'
        readers = self.get_subscriptions_info_by_topic(topic)
        endpoints = {(r.node_namespace, r.node_name) for r in readers}
        connected = all((f'{namespace}/{name}', name) in endpoints
                        for name in ('local_costmap', 'global_costmap'))
        # 처음부터 연결이 없으면 blocked로 기다린다. 한 번 연결된 뒤 끊기면 오류를 기억한다.
        if connected:
            self.dummy_connected = True
        else:
            if getattr(self, 'dummy_connected', False):
                self.dummy_fault = True
            self.get_logger().error('더미 회피용 전역·지역 비용지도 구독 미확인',
                                    throttle_duration_sec=3.)
        return connected

    # 부모의 인계 검사에 더미 연결 조건을 추가한다.
    def handoff_status(self):
        if not self.dummy_ready():
            return 'stopped' if self.dummy_fault else 'blocked'
        return super().handoff_status()

    # 추종·탐색·일시 정지 중에도 연결을 검사한다. 더미가 화면에 항상 보여야 하는 조건은 없다.
    def _control(self):
        if (not self.closing and self.state in (base.SEARCH, base.FOLLOW, PAUSE)
                and not self.dummy_ready()):
            self._finish('더미 위치 또는 비용지도 연결 확인 실패 · 정지')
            return
        super()._control()

    def _detect(self):
        previous = self.view
        self._detect_v36()
        if self.view is not previous and self.view is not None and self.state == FOLLOW:
            cv2.putText(self.view, 'Nav2 ' + self.route_state, (8, 50), 0, 0.65, (0, 255, 255), 2)

    def _run_yolo(self, image):
        """한 번 추론하고 추종 후보와 비용지도 관측을 분리한다."""
        classes = [self.class_id]
        if self.dummy_id is not None:
            classes.append(self.dummy_id)
        result = self.model(image, classes=classes,
                            imgsz=704, conf=self.min_confidence, verbose=False)[0]
        cars, dummies = [], []
        for box in result.boxes:
            cls = int(box.cls[0])
            item = (float(box.conf[0]), tuple(box.xyxy[0].tolist()))
            if cls == self.class_id:
                cars.append(item)
            elif cls == self.dummy_id:
                dummies.append(item)
        return cars, dummies

    # 선택 기능이다. 더미의 위치는 비용지도에 보낸다. RC카의 추종 후보 목록에는 넣지 않는다.
    def _publish_dummies(self, boxes, rgb, depth, info, header, received):
        if not boxes:
            return
        fixed = getattr(self, 'fixed_dummy', None)
        if fixed is not None and fixed.xy is not None:
            return
        transform = self._camera_to_odom(header)
        # RGB 상자 좌표를 깊이 영상 크기에 맞춰 확대·축소한다. 깊이 중앙값 z의 단위는 m다.
        sx, sy = depth.shape[1] / info.width, depth.shape[0] / info.height
        for confidence, box in boxes:
            x1, y1, x2, y2 = box
            z = median_depth_m(depth, (x1*sx, y1*sy, x2*sx, y2*sy))
            label = f'dummy {confidence:.2f} unavailable'
            if (z is not None and transform is not None and
                    time.monotonic() - received < SIGHTING_TIMEOUT_S):
                u, v = (x1+x2)/2, (y1+y2)/2
                # 상자 중심을 X=(u-cx)Z/fx, Y=(v-cy)Z/fy로 복원하고 촬영 당시 odom의 평면 좌표를 얻는다.
                x, y = transform_xy(transform, (u-info.k[2])*z/info.k[0],
                                    (v-info.k[5])*z/info.k[4], z)
                if math.isfinite(x) and math.isfinite(y):
                    point = PointStamped()
                    point.header.frame_id = FIXED_FRAME
                    point.header.stamp = header.stamp
                    point.point.x, point.point.y = x, y
                    # 통합 실행은 여기서 odom → map 변환을 요청한다. 성공하면 이후 더미 관측은 무시한다.
                    if fixed is not None:
                        if fixed.oak(point):
                            return
                        self.dummy_fault = True
                        return
                    # FixedDummy가 없는 경우에만 개별 odom 관측을 보낸다.
                    self.dummy_pub.publish(point)
                    label = f'dummy {confidence:.2f} {z:.2f}m'
            # 아예 검출되지 않은 경우는 위에서 반환했다. 여기서는 보인 더미의 위치를 계산하지 못한 경우를 처리한다.
            if label.endswith('unavailable'):
                if self.stage == 'handoff' and (fixed is None or fixed.xy is None):
                    self.dummy_fault = True
                self.get_logger().warn('더미 위치 미확인 · Depth/TF/영상 지연 확인',
                                       throttle_duration_sec=2.)
            cv2.rectangle(rgb, (int(x1), int(y1)), (int(x2), int(y2)), (0, 150, 255), 2)
            cv2.putText(rgb, label, (int(x1), max(16, int(y1)-4)), 0, .5, (0, 150, 255), 2)

    # 영상 한 쌍을 받아 카메라 정보 확인 → 상자 검출 → 거리 계산 → 위치 기억 순으로 처리한다.
    def _detect_v36(self):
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
        # 한 번의 추론 결과를 역할별로 나눈다. 더미 옵션을 켜도 follow_takeover를 허용할 수 있는 대상은 RC카뿐이다.
        cars, dummies = self._run_yolo(rgb)
        self._publish_dummies(dummies, rgb, depth, info, rgb_msg.header, now)
        for confidence, box in cars:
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
            # 직전 프레임에 남은 차를 두 번 세지 않도록 이번 관측 시각과 비교한다.
            # 연속 검출은 인계 준비 조건이다. 실제 FOLLOW 전환은 V3.1 takeover_callback이 맡는다.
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

# 인식과 제어 콜백을 따로 처리할 수 있도록 실행기를 구성한다. 실제 처리 FPS는 타이머 설정과 다를 수 있다.
def main():
    args = sys.argv + ['--ros-args', '-r', '__node:=follow_rccar_v3_6']
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    executor = MultiThreadedExecutor(num_threads=3)
    title = 'RCcar V3.6 | NavigateToPose | Q / ESC'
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
