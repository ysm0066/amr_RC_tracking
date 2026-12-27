"""03 · 동기화한 RGB와 깊이 → RC카 ID별 카메라 3D 좌표(m). 주행하지 않는다."""
import cv2
from geometry_msgs.msg import PointStamped
import numpy as np

from camera import CameraNode, SIZE, run
from track import track_objects


def decode_depth(msg):
    # robot3의 compressedDepth는 PNG 앞에 보통 12바이트 전송 헤더가 붙는다.
    # IMREAD_UNCHANGED로 읽어야 16비트 mm 값이 8비트 밝기로 바뀌지 않는다.
    encoding, _, codec = msg.format.partition(';')
    if encoding.strip() != '16UC1' or codec.split() not in (
            ['compressedDepth'], ['compressedDepth', 'png']):
        raise ValueError(f'16UC1 compressedDepth PNG 필요 · 수신 {msg.format}')
    offset = bytes(msg.data[:20]).find(b'\x89PNG\r\n\x1a\n')
    if offset not in (0, 12):
        raise ValueError('깊이 PNG 헤더 오류')
    depth = cv2.imdecode(np.frombuffer(msg.data, np.uint8, offset=offset), cv2.IMREAD_UNCHANGED)
    if depth is None or depth.ndim != 2 or depth.dtype != np.uint16:
        raise ValueError('16비트 깊이 복원 실패')
    return depth


def check_alignment(header, depth_msg, info, depth):
    # 시각을 맞춰도 두 카메라의 화각이 자동으로 일치하지는 않는다.
    # 프레임 이름, 해상도, 초점거리와 주점을 확인하고 실제 정렬은 03 화면에서 확인한다.
    if info is None or not header.frame_id or not (
            header.frame_id == depth_msg.header.frame_id == info.header.frame_id):
        raise ValueError('RGB, 정렬된 Depth, CameraInfo의 광학 프레임을 확인하세요.')
    if (info.width, info.height) != (SIZE, SIZE) or depth.shape[0] != depth.shape[1]:
        raise ValueError(f'RGB {SIZE}×{SIZE}와 정렬된 정사각형 깊이가 필요합니다. Depth {depth.shape}')
    fx, cx, fy, cy = info.k[[0, 2, 4, 5]]
    if not (np.isfinite([fx, cx, fy, cy]).all() and fx > 0 and fy > 0
            and 0 <= cx < SIZE and 0 <= cy < SIZE):
        raise ValueError('CameraInfo의 초점거리 또는 주점 오류')
    if not np.any((depth > 200) & (depth < 5000)):
        raise ValueError('유효한 깊이 픽셀이 없습니다.')


def camera_point(box, depth, info, header):
    # 박스 가장자리의 배경과 측정 실패값을 제외하고 중앙 40%의 중앙값을 구한다.
    x1, y1, x2, y2 = box
    u, v = (x1 + x2) / 2, (y1 + y2) / 2
    dx, dy = (x2 - x1) * 0.2, (y2 - y1) * 0.2
    scale = depth.shape[1] / SIZE
    roi = depth[int((v-dy)*scale):int((v+dy)*scale)+1,
                int((u-dx)*scale):int((u+dx)*scale)+1]
    valid = roi[(roi > 200) & (roi < 5000)]
    if valid.size < max(5, roi.size * 0.1):
        return None

    # 핀홀 카메라 역투영. 광학 좌표계는 오른쪽 +X, 아래 +Y, 정면 +Z이다.
    z = float(np.median(valid)) / 1000.0
    point = PointStamped(header=header)
    point.point.x = float((u - info.k[2]) * z / info.k[0])
    point.point.y = float((v - info.k[5]) * z / info.k[4])
    point.point.z = z
    return point


def measure(node, image, header, depth_msg, info):
    depth = decode_depth(depth_msg)
    check_alignment(header, depth_msg, info, depth)
    result = track_objects(node.model, image, node.confidence, classes=[node.car_id])

    # 컬러맵은 확인용이다. 실제 거리는 원본 depth 배열에서 구한다.
    gray = np.clip(depth.astype(float) * 255 / 5000, 0, 255).astype(np.uint8)
    heat = cv2.applyColorMap(gray, cv2.COLORMAP_TURBO)
    heat[depth == 0] = 0
    heat = cv2.resize(heat, (SIZE, SIZE), interpolation=cv2.INTER_NEAREST)
    targets = {}
    for box in result.boxes:
        bounds = box.xyxy[0].tolist()
        point = camera_point(bounds, depth, info, header)
        track_id = int(box.id.item()) if box.id is not None else None
        # 빈 사전은 차량 없음, 값이 None인 항목은 차가 보이지만 거리를 모른다는 뜻이다.
        targets[track_id] = point
        x1, y1, x2, y2 = map(int, bounds)
        label = f'ID {track_id}  {box.conf.item():.2f}  '
        label += f'Z {point.point.z:.2f} m' if point else 'NO DEPTH'
        for frame in (image, heat):
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.drawMarker(frame, ((x1+x2)//2, (y1+y2)//2), (0, 255, 0), 0, 14, 2)
        cv2.putText(image, label, (x1, max(22, y1-6)), 0, 0.58, (0, 255, 0), 2)
    return np.hstack((image, heat)), targets


class DepthTracker(CameraNode):
    window_size = (1120, 560)

    def __init__(self):
        super().__init__('rccar_depth_v1', use_depth=True)

    def process_frame(self, image, header, depth, info):
        return measure(self, image, header, depth, info)


def main():
    run(DepthTracker)


if __name__ == '__main__':
    main()
