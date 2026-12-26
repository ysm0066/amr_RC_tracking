"""
[2_0_a] 이미지 퍼블리셔

웹캠 영상을 읽어서 /image_raw 토픽으로 계속 내보내는 노드.
웹캠을 열 수 없으면 움직이는 원이 그려진 테스트 영상을 대신 보낸다.

    웹캠 --(OpenCV)--> [image_publisher] --/image_raw--> [image_subscriber]

실행:
    ros2 run pub_sub_example image_publisher
    ros2 run pub_sub_example image_publisher --ros-args -p camera_index:=2   # 다른 카메라
"""

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image

FPS = 30
WIDTH, HEIGHT = 640, 480  # 테스트 영상의 크기


class ImagePublisher(Node):

    def __init__(self):
        # 'image_publisher' 가 `ros2 node list` 에 보이는 노드 이름이 된다.
        super().__init__('image_publisher')

        # 퍼블리셔 생성: (메시지 타입, 토픽 이름, 큐 크기)
        # 큐 크기 10 = 전송이 밀릴 때 최근 메시지를 10개까지 보관한다.
        self.publisher = self.create_publisher(Image, '/image_raw', 10)

        # OpenCV 이미지(numpy 배열)와 ROS Image 메시지는 형식이 달라서 변환기가 필요하다.
        self.bridge = CvBridge()

        # 파라미터로 만들어 두면 코드를 고치지 않고 실행할 때 카메라 번호를 바꿀 수 있다.
        self.declare_parameter('camera_index', 0)
        camera_index = self.get_parameter('camera_index').value

        self.camera = cv2.VideoCapture(camera_index)
        self.use_camera = self.camera.isOpened()
        if self.use_camera:
            self.get_logger().info(f'카메라 {camera_index}번 영상을 보냅니다.')
        else:
            self.get_logger().warning(
                f'카메라 {camera_index}번을 열 수 없어 테스트 영상을 보냅니다.')

        self.frame_count = 0

        # 1/FPS 초마다 timer_callback 을 자동으로 호출한다.
        # while 문으로 직접 반복하면 노드가 다른 일을 처리하지 못하므로 타이머를 쓴다.
        self.timer = self.create_timer(1.0 / FPS, self.timer_callback)

    def timer_callback(self):
        """프레임 한 장을 준비해서 토픽으로 보낸다."""
        if self.use_camera:
            ok, frame = self.camera.read()
            if not ok:
                # 가끔 한 장을 못 읽을 수 있다. 이번 차례만 건너뛴다.
                self.get_logger().warning('카메라에서 프레임을 읽지 못했습니다.')
                return
        else:
            frame = self.make_test_frame()

        # OpenCV 이미지 -> ROS 메시지. OpenCV 는 색 순서가 RGB 가 아니라 BGR 이다.
        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')

        # header 에 찍은 시각과 좌표계 이름을 적어 두면 받는 쪽에서 활용할 수 있다.
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera'

        self.publisher.publish(msg)
        self.frame_count += 1

        # 매번 출력하면 1초에 30줄이 쌓이므로 약 1초에 한 번만 출력한다.
        if self.frame_count % FPS == 0:
            self.get_logger().info(f'보낸 이미지: {self.frame_count}장')

    def make_test_frame(self):
        """검은 배경에 초록 원이 왼쪽에서 오른쪽으로 움직이는 영상을 만든다."""
        frame = np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)  # (세로, 가로, 색상 3채널)
        x = (self.frame_count * 5) % WIDTH
        cv2.circle(frame, (x, HEIGHT // 2), 40, (0, 255, 0), -1)  # -1 = 안을 채움
        return frame

    def destroy_node(self):
        # 카메라를 놓아 주지 않으면 다른 프로그램이 카메라를 쓰지 못할 수 있다.
        self.camera.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)      # ROS2 통신 시작
    node = ImagePublisher()
    try:
        rclpy.spin(node)       # 종료될 때까지 콜백(타이머)을 계속 처리
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                   # Ctrl+C 는 정상 종료이므로 에러로 보지 않는다
    finally:
        node.destroy_node()    # 카메라 등 자원 정리
        rclpy.try_shutdown()   # ROS2 통신 종료 (이미 종료됐으면 그냥 넘어감)


if __name__ == '__main__':
    main()
