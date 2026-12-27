"""차량 위치를 기억하는 방법. 촬영 시점에는 odom에 저장하고 제어 시점에는 base_link로 읽는다."""
from collections import namedtuple
import math
import time

import numpy as np
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

from .sensors import SIGHTING_TIMEOUT_S
from .vision import transform_xy

FIXED_FRAME = 'odom'        # RCcar 위치를 기억할 좌표계
ROBOT_FRAME = 'base_link'   # 로봇 몸체 중심
MEMORY_TIMEOUT_S = 2.0      # 여러 대 중 추적 대상을 고르는 데만 사용
ODOM_TIMEOUT_S = 0.5        # odom이 이만큼 끊기면 로봇 위치를 모르므로 기억을 쓰지 않는다
LOST_MIN_MISSES = 4         # RCcar가 없는 영상을 연속으로 이만큼 받아야 놓친 것으로 본다

LOST_TIMEOUT_S = 1.5        # 유실 판정에는 이 시간과 LOST_MIN_MISSES를 함께 적용한다.
# RCcar를 한 번 본 기록. distance는 거리를 재지 못하면 None, bearing은 왼쪽이 +
Sighting = namedtuple('Sighting', 'time distance bearing hits')


class Tracker:
    def __init__(self, node):
        self.node = node
        self.sighting = None
        self.target_xy = None           # 기억한 RCcar 위치 (odom 좌표)
        self.target_time = -math.inf    # 그 위치를 본 시각
        self.misses = 0                 # RCcar가 없는 영상을 연속으로 받은 횟수
        self.odom_time = -math.inf      # 마지막으로 odom을 받은 시각

        # 여기서는 로봇별 TF를 직접 구독해 변환을 저장하고 odom 갱신 시각도 기록한다.
        # 이름 앞에 "/"가 없으므로 __ns:=/robot3이면 자동으로 /robot3/tf가 된다.
        self.tf_buffer = Buffer()
        group = MutuallyExclusiveCallbackGroup()
        node.create_subscription(TFMessage, 'tf', self.tf_callback, QoSProfile(depth=100),
                                 callback_group=group)
        # 정적 변환은 자주 발행되지 않아 늦게 구독해도 이전 값을 받도록 transient local을 쓴다.
        node.create_subscription(
            TFMessage, 'tf_static', self.static_tf_callback,
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=group)

    def tf_callback(self, msg):
        for transform in msg.transforms:
            self.tf_buffer.set_transform(transform, 'robot')
            if (transform.header.frame_id, transform.child_frame_id) == (FIXED_FRAME, ROBOT_FRAME):
                self.odom_time = time.monotonic()

    def static_tf_callback(self, msg):
        for transform in msg.transforms:
            self.tf_buffer.set_transform_static(transform, 'robot')

    def clear(self):
        # 탐색을 새로 시작하거나 영상 지연이 풀리면 이전 차의 위치와 연속 횟수도 지운다.
        self.sighting = self.target_xy = None
        self.misses = 0

    def odom_ready(self):
        return time.monotonic() - self.odom_time <= ODOM_TIMEOUT_S

    # 촬영 후 로봇이 회전했더라도 관측 당시의 방향을 사용하려고 영상의 stamp로 변환을 조회한다.
    def camera_to_odom(self, header):
        """사진을 찍은 시각의 카메라 → odom 변환. 구할 수 없으면 None."""
        try:
            # 찍은 시각을 써야 로봇이 움직이는 중에 찍은 사진도 위치가 맞는다.
            return self.tf_buffer.lookup_transform(
                FIXED_FRAME, header.frame_id, Time.from_msg(header.stamp),
                timeout=Duration(seconds=0.2))
        except TransformException as error:
            self.node.get_logger().warn(f'TF 변환 실패: {error}', throttle_duration_sec=3.0)
            return None

    def remember(self, found, now, header):
        """거리까지 잰 차가 여러 대면 최근 위치에 가장 가까운 한 대를 고른다."""
        last = self.sighting
        recent = last is not None and now - last.time < LOST_TIMEOUT_S
        self.misses = 0 if found else self.misses + 1
        measured = [item for item in found if item[1] is not None]
        transform = self.camera_to_odom(header) if measured else None
        if transform is not None:
            # 각 후보는 (신뢰도, 거리, 방위각, 카메라 기준 3차원 점) 순서다.
            candidates = [(item, transform_xy(transform, *item[3])) for item in measured]
            if self.target_xy is not None and now - self.target_time < MEMORY_TIMEOUT_S:
                chosen, xy = min(candidates, key=lambda pair: math.dist(pair[1], self.target_xy))
            else:
                chosen, xy = max(candidates, key=lambda pair: pair[0][0])
            self.target_xy, self.target_time = xy, now
        else:
            # TF나 깊이가 없으면 방향만 기억한다. current_target에서 전진용 거리를 무효화한다.
            self.target_xy = None
            if not found:
                if last is not None:
                    self.sighting = last._replace(hits=0)
                return
            if recent:
                chosen = min(found, key=lambda item: abs(item[2] - last.bearing))
            else:
                chosen = max(found, key=lambda item: item[0])

        _, distance, bearing, _ = chosen
        self.sighting = Sighting(now, distance, bearing, last.hits + 1 if recent else 1)

    def current_target(self):
        """현재 로봇 기준 거리(m)와 방위각(rad). 새 관측이 없으면 None이다."""
        now = time.monotonic()
        last = self.sighting
        if not last or not last.hits or now - last.time >= SIGHTING_TIMEOUT_S:
            return None
        if (self.target_xy is None or self.target_time != last.time
                or now - self.odom_time >= ODOM_TIMEOUT_S):
            return last._replace(distance=None)
        try:
            tf = self.tf_buffer.lookup_transform(ROBOT_FRAME, FIXED_FRAME, Time())
        except TransformException:
            return last._replace(distance=None)
        x, y = transform_xy(tf, *self.target_xy)
        return Sighting(last.time, math.hypot(x, y), math.atan2(y, x), last.hits)

    def lost(self, search_start):
        # 영상은 들어오지만 차가 4회 이상 빠지고 1.5초를 넘긴 경우다. 영상 자체의 지연은 PAUSE에서 다룬다.
        now = time.monotonic()
        last_seen = self.sighting.time if self.sighting else -math.inf
        return self.misses >= LOST_MIN_MISSES and now - max(last_seen, search_start) > LOST_TIMEOUT_S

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
        if self.node.age(tf.header) > 0.65 or not np.isfinite(xy).all() or not math.isfinite(yaw):
            return None
        return xy, yaw
