"""웹캠과 비용지도 사이의 출동 조건 및 RViz 표시 검사. 장치 접근 없음."""
from collections import deque
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Header

from webcam_rccar_marker_v3_6 import WebcamRccarMarker, HITS


def test_dummy_first_then_moving_car():
    web = WebcamRccarMarker.__new__(WebcamRccarMarker)
    web.avoid = True
    web.show = False
    web.class_id, web.dummy_id = 0, 1
    web.confidence = .6
    web.size = (100, 100)
    web.hull = np.array([[0, 0], [99, 0], [99, 99], [0, 99]], dtype=np.float32)
    web.matrix = np.diag([.01, .01, 1.])
    web.area = web.hull * .01
    web.camera = Mock()
    web.camera.read.return_value = True, np.zeros((100, 100, 3), np.uint8)
    web.dummy = web.proposal = web.locked = None
    web.samples, web.dummy_samples = deque(maxlen=HITS), deque(maxlen=HITS)
    web.mapped = False
    web.model, web.marker_pub, web.propose = Mock(), Mock(), Mock()
    web.get_logger, web.get_clock = Mock(), Mock()
    web.get_clock.return_value.now.return_value.to_msg.return_value = Header().stamp
    boxes = [NS(cls=[1], conf=[.95], xyxy=np.array([[10, 20, 30, 40]]))]
    web.model.predict.return_value = [NS(boxes=boxes)]
    for _ in range(HITS):
        web.camera_callback()
    assert web.proposal == (.2, .4) and web.locked is None
    boxes.append(NS(cls=[0], conf=[.95], xyxy=np.array([[60, 30, 80, 50]])))
    fixed = PointStamped()
    fixed.header.frame_id = 'map'
    fixed.point.x, fixed.point.y = web.proposal
    web.on_fixed(fixed)
    for _ in range(HITS):
        web.camera_callback()
    assert web.locked is None
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.width = grid.info.height = 10
    grid.info.resolution = .125
    grid.data = [0]*100
    # (0.2, 0.4) m를 0.125 m 격자로 바꾸면 열 1, 행 3이다. 너비 10인 배열의 31번 칸을 장애물로 만든다.
    grid.data[31] = 100
    web.on_grid(grid)
    for _ in range(HITS):
        web.camera_callback()
    # 검출 상자를 옮겨도 RViz의 최초 위치가 그대로인지 확인한다.
    boxes[1].xyxy += 10
    web.camera_callback()
    web.marker_callback()
    markers = web.marker_pub.publish.call_args.args[0].markers
    positions = {(m.ns, m.id): (m.pose.position.x, m.pose.position.y) for m in markers}
    assert np.allclose(positions['webcam', 1], (.7, .4))
    assert positions['fixed_dummy', 0] == (.2, .4)
    assert len(markers) == 5  # 보정선 하나, 고정 도형과 이름 두 쌍
