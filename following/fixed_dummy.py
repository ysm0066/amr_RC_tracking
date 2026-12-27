"""자동 출동 한 번에 고정 장애물 하나. 접근 노드 종료 후에도 추종 노드가 소유한다."""
import math
from threading import Lock

from geometry_msgs.msg import PointStamped
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_point
from tf2_ros import TransformException


# 처리 순서 · webcam 또는 oak → accept → publish
# 추종 노드의 구독과 타이머를 빌려 쓴다. 별도 main이나 spin은 필요 없다.
class FixedDummy:
    def __init__(self, node):
        self.node = node
        self.xy = None
        self.guard = Lock()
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
            tf = self.node.tf_buffer.lookup_transform(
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
