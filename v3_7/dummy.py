"""자동 출동 한 번에 고정 장애물 하나. 접근 노드 종료 후에도 추종 노드가 소유한다."""
import math
import time
from threading import Lock

import cv2
from geometry_msgs.msg import PointStamped
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_point
from tf2_ros import TransformException


from .sensors import SIGHTING_TIMEOUT_S
from .vision import measure, transform_xy


# 처리 순서 · webcam 또는 oak → accept → publish
# 추종 노드의 구독과 타이머를 빌려 쓴다. 별도 main이나 spin은 필요 없다.
class FixedDummy:
    def __init__(self, node):
        self.node = node
        self.xy = None
        self.guard = Lock()
        self.connected = False
        self.fault = False
        # 기존 플러그인의 일반 관측 토픽도 유지한다. 고정 모드에서 좌표는 /fixed로 발행한다.
        self.raw_pub = node.create_publisher(PointStamped, 'dummy_obstacle', 10)
        self.pub = node.create_publisher(PointStamped, 'dummy_obstacle/fixed', 1)
        node.create_subscription(PointStamped, 'webcam_dummy', self.webcam, 1)
        node.create_timer(.1, self.publish)

    # 웹캠은 보정 행렬로 이미 map 좌표를 계산했다. 메시지 시각과 현재의 차이가 0.5초 미만이어야 한다.
    def webcam(self, msg):
        if msg.header.frame_id == 'map' and self.node.age(msg.header) < .5:
            self.accept(msg.point, 'webcam')

    # OAK-D 쪽은 촬영 시점의 odom 좌표를 받는다. 같은 시점의 TF를 써서 웹캠과 공통인 map으로 옮긴다.
    def oak(self, msg):
        if self.xy is not None:
            return True
        try:
            tf = self.node.tracker.tf_buffer.lookup_transform(
                'map', msg.header.frame_id, Time.from_msg(msg.header.stamp))
        except TransformException as exc:
            self.node.get_logger().warn(f'더미 map 변환 실패: {exc}', throttle_duration_sec=2.)
            return False
        return self.accept(do_transform_point(msg, tf).point, 'OAK-D')

    def accept(self, point, source):
        if not all(math.isfinite(v) for v in (point.x, point.y)):
            return False
        # 두 카메라가 동시에 도착해도 잠금 안에서 먼저 저장한 한 점만 남는다. 이후 관측과 평균을 내지 않는다.
        with self.guard:
            if self.xy is not None:
                return True
            self.xy = (point.x, point.y)
        self.node.get_logger().info(f'더미 고정 · {source} · map {self.xy} m')
        self.publish()
        return True

    # 최초 고정 직후와 이후 0.1초마다 좌표는 유지하고 시각만 갱신한다. 새로 검출했다는 뜻은 아니다.
    # 발행이 끊기면 비용지도 플러그인이 마지막 메시지의 시각을 기준으로 만료를 처리한다.
    def publish(self):
        if self.xy is None:
            return
        msg = PointStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.point.x, msg.point.y = self.xy
        self.pub.publish(msg)

    def ready(self):
        """시작 전 연결 대기와 주행 도중의 연결 끊김을 구분한다."""
        if self.fault:
            return False
        namespace = self.node.get_namespace().rstrip('/')
        readers = self.node.get_subscriptions_info_by_topic('dummy_obstacle/fixed')
        endpoints = {(r.node_namespace, r.node_name) for r in readers}
        if all((f'{namespace}/{name}', name) in endpoints
               for name in ('local_costmap', 'global_costmap')):
            self.connected = True
            return True
        if self.connected:
            self.fault = True
        self.node.get_logger().error('더미 회피용 전역·지역 비용지도 구독 미확인',
                                     throttle_duration_sec=3.)
        return False

    def observe(self, boxes, rgb, depth, info, header, received):
        # 안 보인 경우는 통과한다. 보였는데 위치를 알 수 없는 경우는 인계 모드에서 오류로 기억한다.
        if not boxes or self.xy is not None:
            return
        transform = self.node.tracker.camera_to_odom(header)
        for confidence, box in boxes:
            _, _, xyz = measure(box, depth, info)
            if (xyz is not None and transform is not None
                    and time.monotonic() - received < SIGHTING_TIMEOUT_S):
                x, y = transform_xy(transform, *xyz)
                if math.isfinite(x) and math.isfinite(y):
                    msg = PointStamped()
                    msg.header.frame_id = 'odom'
                    msg.header.stamp = header.stamp
                    msg.point.x, msg.point.y = x, y
                    if not self.oak(msg):
                        self.fault = True
                    return

            if self.node.handoff and self.xy is None:
                self.fault = True
            self.node.get_logger().warn('더미 위치 미확인 · Depth/TF/영상 지연 확인',
                                        throttle_duration_sec=2.)
            x1, y1, x2, y2 = map(int, box)
            cv2.rectangle(rgb, (x1, y1), (x2, y2), (0, 150, 255), 2)
            cv2.putText(rgb, f'dummy {confidence:.2f} unavailable',
                        (x1, max(16, y1-4)), 0, .5, (0, 150, 255), 2)
