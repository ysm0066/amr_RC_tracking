"""04 · 카메라 3D 좌표 → 로봇 중심 기준 거리와 방향. 주행하지 않는다."""
import math

import cv2
from geometry_msgs.msg import PointStamped
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener

from camera import CameraNode, run
from depth import measure


class TargetTracker(CameraNode):
    window_size = (1120, 560)

    def __init__(self, name='rccar_tf_v1'):
        super().__init__(name, use_depth=True)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.point_pub = self.create_publisher(PointStamped, 'rccar/point_base', 1)

    def process_frame(self, image, header, depth, info):
        view, points = measure(self, image, header, depth, info)
        # 카메라 장착 위치와 각도를 TF로 반영한다. 촬영 당시의 프레임과 시간을 쓴다.
        try:
            transform = self.tf_buffer.lookup_transform(
                'base_link', header.frame_id, Time.from_msg(header.stamp))
        except TransformException as error:
            raise ValueError(f'카메라 → base_link TF 확인 필요 · {error}') from error

        targets = {}
        for row, (track_id, point) in enumerate(points.items()):
            targets[track_id] = None
            if point is None or track_id is None:
                continue
            base = do_transform_point(point, transform)
            base.header.stamp = header.stamp
            x, y = base.point.x, base.point.y
            # base_link에서 +X는 전방, +Y는 왼쪽이다. 따라서 양의 각도는 좌회전이다.
            if x <= 0 or not math.isfinite(math.hypot(x, y)):
                continue
            distance = math.hypot(x, y)
            angle = math.atan2(y, x)
            targets[track_id] = (distance, angle)
            self.point_pub.publish(base)
            text = f'ID {track_id}   base {distance:.2f} m   {math.degrees(angle):+.1f} deg'
            cv2.putText(view, text, (12, 60 + row*28), 0, 0.75, (0, 255, 255), 2)
        return view, targets


def main():
    run(TargetTracker)


if __name__ == '__main__':
    main()
