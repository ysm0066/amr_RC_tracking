"""OAK-D 영상 계산. 상자 중심과 깊이로 카메라 기준 위치를 구한다."""
import math

import cv2
import numpy as np
from geometry_msgs.msg import PointStamped
from tf2_geometry_msgs import do_transform_point

MIN_DEPTH_M = 0.2           # 이 값 이하의 depth 값은 버린다
MAX_DEPTH_M = 5.0           # 이 값 이상의 depth 값은 버린다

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


# 상자 가장자리의 바닥이 섞이지 않게 중앙을 쓴다. 예를 들어 790, 800, 4200 mm의 중앙값은 800 mm다.
# 카메라 앞쪽으로 잰 깊이 Z를 m로 돌려준다. 유효한 표본이 없으면 거리를 알 수 없다는 뜻으로 None을 준다.
def median_depth_m(depth, box):
    """
    박스 가운데 영역의 거리(m)를 중앙값으로 구한다. 유효한 값이 없으면 None.

    한 픽셀만 읽으면 depth가 0(측정 실패)일 때가 많아서 영역으로 계산한다.
    """
    # box는 YOLO가 찾은 사각형의 왼쪽 위(x1, y1)와 오른쪽 아래(x2, y2) 픽셀이다.
    x1, y1, x2, y2 = box
    # 가장자리에는 배경이 섞이므로 상하좌우 30%씩 잘라 내고 가운데 40%만 쓴다.
    margin_x, margin_y = (x2 - x1) * 0.3, (y2 - y1) * 0.3
    h, w = depth.shape[:2]
    # 박스가 이미지 밖으로 나가도 오류가 나지 않도록 범위를 이미지 안으로 제한한다.
    left, right = max(0, int(x1 + margin_x)), min(w, int(x2 - margin_x) + 1)
    top, bottom = max(0, int(y1 + margin_y)), min(h, int(y2 - margin_y) + 1)
    values = depth[top:bottom, left:right].astype(np.float32)
    if np.issubdtype(depth.dtype, np.integer):
        values = values / 1000.0  # 16UC1은 mm, 32FC1은 m
    # 측정 실패(0, NaN, 무한대)와 너무 가깝거나 먼 값을 뺀다.
    values = values[np.isfinite(values) & (values > MIN_DEPTH_M) & (values < MAX_DEPTH_M)]
    # 평균과 달리 중앙값은 튀는 값이 몇 개 섞여도 거의 흔들리지 않는다.
    return float(np.median(values)) if values.size else None


# 카메라에서 얻은 점을 다른 좌표계로 회전·이동시킨 뒤 바닥 평면의 x와 y를 사용한다.
def transform_xy(transform, x, y, z=0.0):
    """TF 변환을 적용하고 (x, y)만 돌려준다."""
    point = PointStamped()
    point.point.x, point.point.y, point.point.z = float(x), float(y), float(z)
    moved = do_transform_point(point, transform).point
    return moved.x, moved.y


def measure(box, depth, info):
    """RC카와 더미 모두 같은 카메라 모델을 쓴다. 방향은 왼쪽이 양수다."""
    x1, y1, x2, y2 = box
    u, v = (x1+x2)/2, (y1+y2)/2
    fx, fy = info.k[0], info.k[4]
    cx, cy = info.k[2], info.k[5]
    bearing = math.atan2(cx-u, fx)

    # RGB와 깊이 영상은 화각이 정렬되어 있어야 한다. 여기서는 해상도 차이만 보정한다.
    sx, sy = depth.shape[1] / info.width, depth.shape[0] / info.height
    z = median_depth_m(depth, (x1*sx, y1*sy, x2*sx, y2*sy))
    if z is None:
        return None, bearing, None

    # day3의 역투영 공식이다. Z는 광축 방향 깊이, X는 오른쪽, Y는 아래쪽 거리다.
    # 화면에 표시할 수평 거리는 빗변이다. 주행에는 TF로 변환한 점을 쓴다.
    point = ((u-cx)*z/fx, (v-cy)*z/fy, z)
    return z / math.cos(bearing), bearing, point


def decode_rgb(msg, depth, info):
    """CameraInfo와 크기가 맞는 영상만 반환한다. 깊이는 이미 16비트 배열로 복원했다."""
    if not msg.header.frame_id or info.header.frame_id != msg.header.frame_id:
        raise ValueError('RGB CameraInfo 좌표계 오류')
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    if not (math.isfinite(fx) and fx > 0 and math.isfinite(fy) and fy > 0
            and 0 <= cx < info.width and 0 <= cy < info.height):
        raise ValueError('RGB CameraInfo 초점거리 또는 주점 오류')
    rgb = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
    if rgb is None:
        raise ValueError('RGB 복원 실패')
    h, w = rgb.shape[:2]
    if (info.width, info.height) != (w, h) or abs(w/h - depth.shape[1]/depth.shape[0]) > 0.02:
        raise ValueError('RGB와 Depth 해상도 및 정렬 확인 필요')
    return rgb


def detect(model, image, car_id, dummy_id, confidence):
    """한 번의 추론 결과를 역할별로 나눠 더미가 추종 대상에 섞이지 않게 한다."""
    classes = [car_id] if dummy_id is None else [car_id, dummy_id]
    result = model(image, classes=classes, imgsz=704, conf=confidence, verbose=False)[0]
    cars, dummies = [], []
    for box in result.boxes:
        cls = int(box.cls[0])
        item = (float(box.conf[0]), tuple(box.xyxy[0].tolist()))
        if cls == car_id:
            cars.append(item)
        elif cls == dummy_id:
            dummies.append(item)
    return cars, dummies


def measure_cars(cars, rgb, depth, info):
    found = []
    for confidence, box in cars:
        distance, bearing, point = measure(box, depth, info)
        found.append((confidence, distance, bearing, point))
        x1, y1, x2, y2 = (int(value) for value in box)
        label = f'RCcar {confidence:.2f} '
        label += f'{distance:.2f}m' if distance is not None else 'no depth'
        cv2.rectangle(rgb, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.putText(rgb, label, (x1, max(15, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    return found


def depth_view(rgb, depth, cars):
    """오른쪽에 깊이 영상을 붙이고 중앙값을 측정한 영역을 흰색으로 표시한다."""
    rgb_h, rgb_w = rgb.shape[:2]
    meters = depth.astype(np.float32) / 1000
    gray = np.clip(np.nan_to_num(meters, nan=0, posinf=0, neginf=0), 0, 5)
    heat = cv2.applyColorMap((gray * 51).astype(np.uint8), cv2.COLORMAP_TURBO)
    heat[gray == 0] = 0
    heat = cv2.resize(heat, (rgb_w, rgb_h), interpolation=cv2.INTER_NEAREST)
    for _, (x1, y1, x2, y2) in cars:
        dx, dy = (x2-x1)*0.3, (y2-y1)*0.3
        cv2.rectangle(heat, (int(x1+dx), int(y1+dy)), (int(x2-dx), int(y2-dy)),
                      (255, 255, 255), 2)
    return np.hstack((rgb, heat))
