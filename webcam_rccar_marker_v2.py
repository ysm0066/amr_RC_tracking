"""V2 · 2번 웹캠에서 최초로 안정된 RCcar 위치를 RViz에 표시한다. 이동 명령 없음."""
from collections import deque
from pathlib import Path
import math

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ultralytics import YOLO
from visualization_msgs.msg import Marker, MarkerArray
import yaml

from homography_calibration import DEFAULT_MAP, pixel_to_map, project, read_map


ROOT = Path(__file__).resolve().parent
CALIBRATION = ROOT / 'maps/turtlebot_map2_homography_2.yaml'
WEIGHTS = ROOT / 'yolo26s_default_best.pt'
TITLE = 'RCcar V2 | YOLO26s | R: reset   Q: quit'
HITS = 5
MAX_SPREAD_M = 0.05


def load_calibration():
    data = yaml.safe_load(CALIBRATION.read_text())
    info, image = read_map(DEFAULT_MAP)
    if data['map_info'] != info or data['map_size'] != list(image.shape[::-1]):
        raise ValueError('보정할 때 사용한 지도와 현재 지도가 다릅니다.')
    matrix = np.array(data['camera_to_map_m'], dtype=float)
    points = np.float32(data['camera_points'])
    hull = cv2.convexHull(points)
    if (matrix.shape != (3, 3) or not np.isfinite(matrix).all()
            or np.linalg.matrix_rank(matrix) != 3 or cv2.contourArea(hull) <= 0):
        raise ValueError('보정값을 확인하세요.')
    world = pixel_to_map(info, len(image))
    if not np.allclose(world @ np.array(data['camera_to_pixel']), matrix):
        raise ValueError('보정 행렬과 지도 좌표가 일치하지 않습니다.')
    # 새 보정 파일의 카메라 설정과 A, B, C, D 대응을 확인한다.
    if data['camera_index'] != 2 or data['camera_size'] != [640, 480]:
        raise ValueError('2번 웹캠의 640x480 보정 파일을 확인하세요.')
    if (points.shape != (4, 2) or data['corner_order'] != list('ABCD')
            or not np.allclose(project(matrix, points), data['map_points_m'], atol=0.001)):
        raise ValueError('보정 모서리와 지도 좌표가 일치하지 않습니다.')
    return data, image, matrix, hull


def preview_map(info, image):
    # 내비게이션의 map 토픽과 분리된 확인 전용 지도
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.height, msg.info.width = image.shape
    msg.info.resolution = float(info['resolution'])
    x, y, yaw = info['origin']
    msg.info.origin.position.x = float(x)
    msg.info.origin.position.y = float(y)
    msg.info.origin.orientation.z = math.sin(yaw / 2)
    msg.info.origin.orientation.w = math.cos(yaw / 2)
    probability = np.flipud(image).astype(float) / 255
    if not info['negate']:
        probability = 1 - probability
    grid = np.full(image.shape, -1, dtype=np.int8)
    grid[probability < info['free_thresh']] = 0
    grid[probability > info['occupied_thresh']] = 100
    msg.data = grid.ravel().tolist()
    return msg


class WebcamRccarMarker(Node):
    def __init__(self, model, camera, calibration):
        super().__init__('webcam_rccar_marker')
        data, image, self.matrix, self.hull = calibration
        self.size = tuple(data['camera_size'])
        self.model = model
        self.class_id = next(i for i, name in model.names.items() if name == 'RCcar')
        self.camera = camera
        self.samples = deque(maxlen=HITS)
        self.locked = None
        self.done = False
        self.confidence = self.declare_parameter('confidence', 0.6).value
        self.show = self.declare_parameter('show', True).value
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, 'webcam_map', qos)
        self.marker_pub = self.create_publisher(MarkerArray, 'webcam_markers', 1)
        grid = preview_map(data['map_info'], image)
        grid.header.stamp = self.get_clock().now().to_msg()
        self.map_pub.publish(grid)
        self.area = project(self.matrix, self.hull.reshape(-1, 2))
        self.create_timer(0.05, self.camera_callback)
        self.create_timer(0.25, self.marker_callback)
        self.get_logger().info(f'{WEIGHTS.name} · 표시 전용 · 사각형 안에 RC카를 놓으세요. R 재측정 / Q 종료')

    def detect(self, frame):
        # 바운딩 박스 정중앙을 기준으로 보정 영역을 검사하고 지도 좌표로 변환한다.
        result = self.model.predict(frame, classes=[self.class_id], imgsz=640,
                                    conf=self.confidence, verbose=False)[0]
        candidates = []
        for box in result.boxes:
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            center = ((x1 + x2) / 2, (y1 + y2) / 2)
            inside = cv2.pointPolygonTest(self.hull, center, False) >= 0
            color = (50, 230, 70) if inside else (0, 160, 255)
            cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), color, 2)
            cv2.circle(frame, tuple(map(round, center)), 4, color, -1)
            cv2.putText(frame, f'RCcar {float(box.conf[0]):.2f}', (int(x1), int(y1)-5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
            if inside:
                candidates.append(project(self.matrix, center))
        return candidates

    def update_position(self, candidates):
        # 한 대가 연속으로 확인될 때만 최초 위치를 고정한다.
        if self.locked is not None:
            return
        if len(candidates) != 1:
            self.samples.clear()
            return
        self.samples.append(candidates[0])
        if len(self.samples) == HITS:
            median = np.median(self.samples, axis=0)
            if np.max(np.linalg.norm(np.array(self.samples) - median, axis=1)) <= MAX_SPREAD_M:
                self.locked = median
                self.get_logger().info(f'RCcar 위치 고정 · map X {median[0]:.3f} Y {median[1]:.3f} m')
                self.marker_callback()

    def camera_callback(self):
        ok, frame = self.camera.read()
        if not ok or frame.shape[1::-1] != self.size:
            raise RuntimeError(f'웹캠 수신 실패 또는 해상도 불일치 · 보정 해상도 {self.size}')
        # 위치 고정 후에는 로봇 OAK-D 추론에 자원을 양보한다. R로 측정을 재개한다.
        if self.locked is None:
            self.update_position(self.detect(frame))
        if not self.show:
            return
        cv2.polylines(frame, [np.int32(self.hull)], True, (255, 220, 0), 2)
        label = f'Waiting  {len(self.samples)}/{HITS}'
        if self.locked is not None:
            x, y = self.locked
            label = f'LOCKED  X {x:.3f}  Y {y:.3f} m'
            pixel = project(np.linalg.inv(self.matrix), self.locked)
            cv2.circle(frame, tuple(np.rint(pixel).astype(int)), 7, (0, 0, 255), -1)
        cv2.putText(frame, label, (10, 27), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 255), 2)
        cv2.imshow(TITLE, frame)
        key = cv2.waitKey(1) & 255
        if key in (ord('r'), ord('R')):
            self.locked = None
            self.samples.clear()
            self.marker_callback()
            self.get_logger().info('재측정 대기')
        if key in (27, ord('q'), ord('Q')) or cv2.getWindowProperty(TITLE, cv2.WND_PROP_VISIBLE) < 1:
            self.done = True

    def marker_callback(self):
        # 늦게 열린 RViz에도 현재 상태를 전달하고 노드가 꺼지면 마커가 만료된다.
        stamp = self.get_clock().now().to_msg()
        markers = []
        for index, kind in enumerate((Marker.LINE_STRIP, Marker.SPHERE, Marker.TEXT_VIEW_FACING)):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = stamp
            m.ns, m.id, m.type = 'webcam', index, kind
            m.pose.orientation.w = 1.0
            m.lifetime.sec = 2
            m.color.a = 1.0
            if index == 0:
                m.scale.x = 0.025
                m.color.b, m.color.g = 1.0, 0.45
                m.points = [Point(x=float(x), y=float(y), z=0.02)
                            for x, y in [*self.area, self.area[0]]]
            elif self.locked is None:
                m.action = Marker.DELETE
            else:
                x, y = map(float, self.locked)
                m.pose.position = Point(x=x, y=y, z=0.08)
                m.color.r = 1.0
                m.scale.x = m.scale.y = m.scale.z = 0.12
                if index == 2:
                    m.pose.position.x += 0.48
                    m.text = f'RCcar ({x:.2f}, {y:.2f})'
            markers.append(m)
        self.marker_pub.publish(MarkerArray(markers=markers))


def main():
    calibration = load_calibration()
    data = calibration[0]
    print(f'웹캠 보정 파일 · {CALIBRATION}')
    model = YOLO(str(WEIGHTS))
    rclpy.init()
    camera = cv2.VideoCapture(data['camera_index'])
    node = None
    try:
        if not camera.isOpened():
            raise RuntimeError('보정 창을 닫고 웹캠 연결을 확인하세요.')
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, data['camera_size'][0])
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, data['camera_size'][1])
        camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        node = WebcamRccarMarker(model, camera, calibration)
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        camera.release()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
