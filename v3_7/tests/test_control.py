"""V3.7 영상 지연과 정지 동작을 ROS 노드 생성 없이 검사한다."""
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from v3_7 import follower
from v3_7.follower import NavFollower, PAUSE
from v3_7.tracking import Tracker, Sighting


@pytest.fixture
def node(monkeypatch):
    clock = Mock()
    clock.monotonic.return_value = 10.
    monkeypatch.setattr(follower, 'time', clock)
    n = NavFollower.__new__(NavFollower)
    n.get_logger = Mock()
    n._turn = Mock()
    n.dummy = None
    n.tracker = Tracker(Mock())
    n.command = (0., 0.)
    n.closing = n.handoff = False
    n.undock_goal = None
    n.stage = 'follow'
    n.state = follower.FOLLOW
    n.standoff = .8
    n.frame_time = n.depth_time = 9.55
    n.rgb_time = n.scan_time = 10.
    n.clearance = 1.
    n.planner = Mock(cancelling=True)
    n.planner.poll.return_value = None
    n.planner.busy.return_value = False
    n.tracker.map_pose = Mock(return_value=(np.zeros(2), 0.))
    n.tracker.sighting = Sighting(9.55, 2., 0., 9)
    n.tracker.target_xy = (2., 0.)
    return n


def test_pause_cancel_reacquire(node):
    node.control_callback()
    assert node.state == PAUSE
    node.planner.reset.assert_called_once()
    node._turn.assert_called_with(0.)
    follower.time.monotonic.return_value = 10.3
    node.frame_time = 10.2
    node.control_callback()
    assert node.state == PAUSE
    node.planner.cancelling = False
    node.control_callback()
    assert node.state == follower.FOLLOW and node.tracker.sighting is None and node.tracker.target_xy is None
    node.tracker.current_target = Mock()
    for hits in [1, 2, 3]:
        node.frame_time = 10.3 + hits * .1
        follower.time.monotonic.return_value = node.frame_time
        node.tracker.current_target.return_value = Sighting(node.frame_time, 2., 0., hits)
        node.control_callback()
        assert node.planner.update.call_count == int(hits == 3)


def test_search_resume(node):
    node.state = follower.SEARCH
    node.searched_angle = 2.
    node._search_step = Mock()
    node.control_callback()
    node.planner.cancelling = False
    follower.time.monotonic.return_value = 10.35
    node.frame_time = 10.1
    node.control_callback()
    assert node.state == follower.SEARCH and node.searched_angle == 2.
    node._search_step.assert_not_called()


@pytest.mark.parametrize('condition', ['video', 'cancel', 'stop', 'scan', 'nav'])
def test_no_restart(node, condition):
    node.control_callback()
    assert node.state == PAUSE
    node.planner.cancelling = condition == 'cancel'
    if condition == 'stop':
        node.event_callback(SimpleNamespace(data='stop'))
    elif condition == 'scan':
        node.clearance = None
    elif condition == 'nav':
        node.tracker.map_pose.return_value = None
    else:
        follower.time.monotonic.return_value = node.scan_time = 12.
        if condition == 'cancel':
            node.frame_time = 11.95
    node.control_callback()
    assert node.state == follower.IDLE
    node.frame_time = follower.time.monotonic()
    node.control_callback()
    assert node.state == follower.IDLE
    node.planner.update.assert_not_called()


def test_near_car_turn_only(node):
    node.frame_time = node.search_start = 10.
    node.max_turn_speed = .4
    node.planner.cancelling = False
    node.tracker.current_target = Mock(return_value=Sighting(10., .84, .1, 3))
    node.control_callback()
    node.planner.reset.assert_called_once()
    node.planner.update.assert_not_called()
    node._turn.assert_called_once_with(pytest.approx(.15))


def test_search_limit(node):
    node.state = follower.SEARCH
    node.frame_time = node.search_start = 10.
    node.searched_angle = 6 * np.pi
    node.search_turns = 3
    node.target_class = 'RCcar'
    node.planner.cancelling = False
    node.tracker.current_target = Mock(return_value=None)
    node.control_callback()
    assert node.state == follower.IDLE
    node._turn.assert_called_once_with(0.)


@pytest.mark.parametrize('docked', [True, False])
def test_turn_never_undocks(node, docked):
    node.stage = 'turn'
    node.state = follower.IDLE
    node.docked = docked
    node.dock_time = node.frame_time = 10.
    node.target_class = 'RCcar'
    node.planner = None
    node.event_callback(SimpleNamespace(data='start'))
    assert node.state == (follower.IDLE if docked else follower.SEARCH)
    assert node.undock_goal is None
