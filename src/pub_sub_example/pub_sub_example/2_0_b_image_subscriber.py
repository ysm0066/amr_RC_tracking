"""
[2_0_b] 이미지 서브스크라이버

/image_raw 토픽의 이미지를 받아 화면 창에 띄우는 노드.
2_0_a_image_publisher.py 와 짝이다.

실행 (2_0_a 를 먼저 켠 뒤 다른 터미널에서):
    ros2 run pub_sub_example image_subscriber
종료: 터미널에서 Ctrl+C
"""

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image


class ImageSubscriber(Node):

    def __init__(self):
        super().__init__('image_subscriber')

        self.bridge = CvBridge()

        # 서브스크라이버 생성: (메시지 타입, 토픽 이름, 받았을 때 부를 함수, 큐 크기)
        # 메시지 타입과 토픽 이름이 퍼블리셔와 똑같아야 연결된다.
        self.subscription = self.create_subscription(
            Image, '/image_raw', self.image_callback, 10)

        self.get_logger().info('/image_raw 이미지를 기다리는 중...')

    def image_callback(self, msg):
        """이미지가 도착할 때마다 ROS 가 자동으로 호출한다. msg 가 받은 이미지다."""
        # ROS 메시지 -> OpenCV 이미지 (퍼블리셔에서 한 변환의 반대)
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # 이미지 처리(YOLO 추론 등)를 추가한다면 이 자리에 넣으면 된다.

        cv2.imshow('image_subscriber', frame)
        cv2.waitKey(1)  # 1ms 동안 창을 갱신한다. 이 줄이 없으면 창에 영상이 나오지 않는다.

    def destroy_node(self):
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ImageSubscriber()
    try:
        rclpy.spin(node)       # 메시지가 올 때마다 image_callback 실행
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
