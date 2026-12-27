"""공통 수신부 · 2_1_e, 2_4_h, 3_3_b_ts 실습을 참고한다.

ROS 콜백은 메시지만 큐에 넣는다. 작업 스레드에서 압축을 풀고 각 실습의
process_frame()을 실행한다. 화면 표시와 로봇 제어는 메인 스레드가 담당한다.
"""
from pathlib import Path
from queue import Empty, Queue
import signal
from threading import Thread
import time
from typing import NamedTuple

import cv2
from cv_bridge import CvBridge
from message_filters import ApproximateTimeSynchronizer, Subscriber
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, CompressedImage
from builtin_interfaces.msg import Time
from ultralytics import YOLO

WEIGHTS = Path(__file__).resolve().parent.parent / 'yolo26n_v3_best.pt'
RGB = 'oakd/rgb/image_raw/compressed'
DEPTH = 'oakd/stereo/image_raw/compressedDepth'
SIZE = 704


class Observation(NamedTuple):
    # 한 프레임의 시각과 위치를 함께 넘겨 다른 프레임끼리 섞이지 않게 한다.
    stamp: Time
    depth_stamp: Time | None
    received: float
    targets: dict


class CameraNode(Node):
    def __init__(self, name, use_depth=False):
        # TransformListener의 절대 토픽도 실행 시 지정한 로봇 네임스페이스로 맞춘다.
        super().__init__(name, cli_args=['--ros-args', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static'])
        self.show = self.declare_parameter('show', True).value
        self.confidence = self.declare_parameter('confidence', 0.6).value
        if not 0 < self.confidence <= 1:
            raise ValueError('confidence는 0 초과 1 이하로 입력하세요.')
        self.model = YOLO(str(WEIGHTS))
        self.car_id = next(i for i, label in self.model.names.items() if label == 'RCcar')
        self.bridge = CvBridge()
        self.info = None
        self.image_queue = Queue(maxsize=1)
        self.thread = Thread(target=self.detection_loop)
        self.running = True
        self.view = None
        self.observation = None
        self.debug_pub = self.create_publisher(CompressedImage, 'follow_detection/compressed', 1)

        # 01~02는 RGB만 있어도 실습할 수 있다. 03부터 같은 시점의 깊이를 함께 받는다.
        qos = QoSProfile(depth=2, reliability=qos_profile_sensor_data.reliability)
        if use_depth:
            self.create_subscription(CameraInfo, 'oakd/rgb/camera_info', self.info_callback, qos)
            self.rgb_sub = Subscriber(self, CompressedImage, RGB, qos_profile=qos)
            self.depth_sub = Subscriber(self, CompressedImage, DEPTH, qos_profile=qos)
            self.sync = ApproximateTimeSynchronizer(
                [self.rgb_sub, self.depth_sub], queue_size=5, slop=0.1)
            self.sync.registerCallback(self.listener_callback)
        else:
            self.create_subscription(CompressedImage, RGB, self.listener_callback, qos)
        self.get_logger().info(f'{WEIGHTS.name} · YOLO {SIZE}×{SIZE} · {RGB} 수신 대기')

    def info_callback(self, msg):
        self.info = msg

    def listener_callback(self, rgb_msg, depth_msg=None):
        # 추론이 밀리면 아직 처리하지 않은 과거 영상을 최신 영상으로 교체한다.
        try:
            self.image_queue.get_nowait()
        except Empty:
            pass
        self.image_queue.put_nowait((rgb_msg, depth_msg, self.info, time.monotonic()))

    def detection_loop(self):
        while self.running:
            try:
                rgb, depth, info, received = self.image_queue.get(timeout=0.1)
            except Empty:
                continue
            try:
                image = self.bridge.compressed_imgmsg_to_cv2(rgb, desired_encoding='bgr8')
                if image is None:
                    raise ValueError('압축 RGB 복원 실패')
                h, w = image.shape[:2]
                if (w, h) != (SIZE, SIZE):
                    raise ValueError(f'RGB {w}×{h} 수신 · OAK-D 원본 704×704 필요')
                view, targets = self.process_frame(image, rgb.header, depth, info)
                # 촬영 시각과 수신 시각을 보존한다. 추론이 끝난 시각으로 바꾸지 않는다.
                depth_stamp = depth.header.stamp if depth is not None else None
                self.observation = Observation(rgb.header.stamp, depth_stamp, received, targets)
                self.view = (received, view)
                if self.debug_pub.get_subscription_count():
                    msg = self.bridge.cv2_to_compressed_imgmsg(view)
                    msg.header = rgb.header
                    self.debug_pub.publish(msg)
            except Exception as error:
                # 통신·추론 오류는 '차가 안 보임'과 다르다. 추종 노드는 정지해야 한다.
                self.observation = None
                self.view = None
                self.get_logger().error(f'영상 처리 실패 · {error}', throttle_duration_sec=2.0)

    def close(self):
        self.running = False
        if self.thread.is_alive():
            self.thread.join()


def run(node_class):
    # Ctrl+C가 들어와도 정지 명령을 보낸 다음 ROS를 종료한다.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = None
    try:
        node = node_class()
        title = node.get_name() + ' | Q / ESC'
        waiting = np.zeros((420, 704, 3), np.uint8)
        cv2.putText(waiting, 'Waiting for camera ...', (65, 210), 0, 1, (0, 220, 255), 2)
        if node.show:
            cv2.namedWindow(title, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(title, *node.window_size)
        node.thread.start()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.show:
                view = node.view
                fresh = view is not None and time.monotonic() - view[0] < 1.0
                cv2.imshow(title, view[1] if fresh else waiting)
                if (cv2.waitKey(1) & 255 in (27, ord('q'), ord('Q'))
                        or cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.try_shutdown()
