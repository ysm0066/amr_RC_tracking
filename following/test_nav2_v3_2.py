"""노드 생성이나 로봇 연결 없이 압축 영상, 경로 검증, 정지 조건을 검사한다."""
import time
from unittest.mock import Mock

import cv2
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
import numpy as np
import pytest
from sensor_msgs.msg import CompressedImage

from follow_rccar_v3_2 import NavFollower, base, decode_depth, sensor_error
from nav2_route_v3_2 import Costmap, RoutePlanner, checked_points, waypoint


ROBOT = np.array([1., 2.5])
CAR = np.array([4.3, 2.5])
GOAL = np.array([3.5, 2.5])


def make_grid(obstacle=0):
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.width = msg.info.height = 100
    msg.info.resolution = 0.05
    cells = np.zeros((100, 100), dtype=np.int8)
    cells[41:60, 43:46] = obstacle
    msg.data = cells.flatten().tolist()
    return Costmap(msg)


def make_path(*points):
    path = Path()
    path.header.frame_id = 'map'
    for x, y in points:
        pose = PoseStamped()
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        path.poses.append(pose)
    return path


@pytest.mark.parametrize('header', [b'', bytes(12)])
def test_depth(header):
    image = np.full((704, 704), 1260, dtype=np.uint16)
    msg = CompressedImage(format='16UC1; compressedDepth png')
    msg.data = header + cv2.imencode('.png', image)[1].tobytes()
    assert np.array_equal(decode_depth(msg), image)
    msg.format = '32FC1; compressedDepth png'
    with pytest.raises(ValueError):
        decode_depth(msg)


def test_warn():
    assert not sensor_error(10, 10, 10, 10, 10, 0.25)
    assert 'scan' in sensor_error(10, 10, 10, 10, 8, 1.)
    assert '유효값' in sensor_error(10, 10, 10, 10, 10, None)
    assert 'RGB 지연' in sensor_error(10, 9, 9, 10, 10, 1.)
    assert 'Depth 지연' in sensor_error(10, 9, 10, 9, 10, 1.)
    assert '추론' in sensor_error(10, 9, 10, 10, 10, 1.)


@pytest.mark.parametrize('obstacle', [100, 99, -1])
def test_detour(obstacle):
    grid = make_grid(obstacle)
    direct = make_path(ROBOT, GOAL)
    assert checked_points(direct, grid, ROBOT, CAR, GOAL, .8) is None
    path = make_path(ROBOT, (1.6, 1.5), (2.8, 1.5), GOAL)
    route = checked_points(path, grid, ROBOT, CAR, GOAL, .8)
    point = waypoint(grid, route, ROBOT, CAR, .8)
    assert point[1] < ROBOT[1] and grid.segment(ROBOT, point)


def test_planner():
    # 모의 액션 응답만 사용한다. 실제 Nav2나 로봇으로는 요청을 보내지 않는다.
    planner = RoutePlanner.__new__(RoutePlanner)
    planner.reset()
    planner.node = Mock()
    planner.node.get_clock().now().to_msg.return_value = PoseStamped().header.stamp
    planner.grid, planner.grid_time = make_grid(), time.monotonic()
    planner.client, planner.pub = Mock(), Mock()
    handle = planner.client.send_goal_async.return_value.result.return_value
    response = handle.get_result_async.return_value.result.return_value
    response.status = 4
    response.result.error_code = 0
    response.result.path = make_path(ROBOT, GOAL)
    assert planner.next_point(ROBOT, CAR, .8) is None
    assert planner.next_point(ROBOT, CAR, .8) is None
    assert planner.next_point(ROBOT, CAR, .8) is not None
    planner.grid = make_grid(100)
    assert planner.next_point(ROBOT, CAR, .8) is None
    planner.grid = make_grid()
    assert planner.next_point(ROBOT, CAR + [0., .5], .8) is None
    planner.grid_time -= 3.
    assert planner.next_point(ROBOT, CAR, .8) is None
    assert planner.route is None and planner.pending is None


def test_stop_and_follow():
    node = Mock(search_start=1., max_speed=.3, max_turn_speed=.4, clearance=2., standoff=.8)
    node.map_pose.return_value = ROBOT, 0.
    node._is_lost.return_value = False
    node._current_target.return_value = base.Sighting(2., 2., 0., 3)
    node.planner.next_point.return_value = None
    NavFollower._follow_step(node)
    node._drive.assert_called_with(0., 0.)
    node.planner.next_point.return_value = ROBOT + [.35, 0.]
    NavFollower._follow_step(node)
    node._drive.assert_called_with(.3, 0.)
    node.clearance = .43
    NavFollower._follow_step(node)
    node._drive.assert_called_with(0., 0.)
    node.clearance = 2.
    node._current_target.return_value = None
    NavFollower._follow_step(node)
    node._drive.assert_called_with(0., 0.)
    node.planner.reset.assert_called_once()
