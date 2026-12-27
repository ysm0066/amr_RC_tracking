"""ROS 노드나 로봇 없이 계산 과정만 검사한다. python3 -m pytest -q etc/rccar_v1"""
import cv2
import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo, CompressedImage, LaserScan
from std_msgs.msg import Header

from depth import camera_point, check_alignment, decode_depth
from motion import TargetLock, clearance, follow_speed


def test_depth_and_back_projection():
    depth = np.full((704, 704), 1300, np.uint16)
    depth[352, 402] = 0  # 중심 한 점의 측정 실패를 중앙값으로 보완한다.
    png = cv2.imencode('.png', depth)[1].tobytes()
    msg = CompressedImage(format='16UC1; compressedDepth png', data=bytes(12)+png)
    msg.header.frame_id = 'camera'
    header = Header(frame_id='camera')
    info = CameraInfo(header=header, width=704, height=704,
                      k=[500., 0., 352., 0., 500., 352., 0., 0., 1.])
    restored = decode_depth(msg)
    np.testing.assert_array_equal(restored, depth)
    check_alignment(header, msg, info, restored)
    point = camera_point((352, 302, 452, 402), restored, info, header)
    assert point.point.z == pytest.approx(1.30)
    assert point.point.x == pytest.approx(0.13)
    msg.header.frame_id = 'unregistered'
    with pytest.raises(ValueError):
        check_alignment(header, msg, info, restored)
    msg.format = '32FC1; compressedDepth png'
    with pytest.raises(ValueError):
        decode_depth(msg)


def test_keep_id_and_recover():
    lock = TargetLock()
    first = {7: (1.1, -0.3)}
    assert lock.update(first, 0.0) is None
    assert lock.update(first, 0.1) is None
    assert lock.update({**first, 8: (0.9, 0.2)}, 0.2) == first[7]
    assert lock.update({8: (0.9, 0.2)}, 0.3) is None
    assert lock.track_id == 7 and lock.direction == -1
    assert lock.update({7: None}, 0.4) is None
    assert lock.update({}, 1.8) is None
    assert lock.track_id is None and lock.direction == -1


def test_align_follow_hold():
    def speed(distance, angle, front=2.0):
        return follow_speed(distance, angle, front, 0.8, 0.3, 0.4)
    assert speed(1.5, 0.4) == (0., 0.4)
    assert speed(1.5, -0.4) == (0., -0.4)
    assert speed(1.5, 0.) == (0.3, 0.)
    assert speed(0.8, 0.) == (0., 0.)
    assert speed(0.5, 0.) == (0., 0.)
    assert speed(1.5, 0., 0.42) == (0., 0.)
    assert speed(1.5, 0., None) == (0., 0.)


def test_scan():
    scan = LaserScan(angle_min=-1.570796, angle_increment=0.01,
                     range_min=0.05, range_max=8.0, ranges=[0.46])
    assert clearance(scan) == pytest.approx(0.42)
    scan.ranges = [float('nan')]
    assert clearance(scan) is None
