"""V3.4 영상 지연과 정지 동작을 ROS 노드 생성 없이 검사한다."""
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

import follow_rccar_v3_4 as v4
from follow_rccar_v3_4 import NavFollower, base, PAUSE


@pytest.fixture
def node(monkeypatch):
    clock = Mock()
    clock.monotonic.return_value = 10.
    monkeypatch.setattr(v4, 'time', clock)
    n = NavFollower.__new__(NavFollower)
    n.get_logger = Mock()
    n._drive = Mock()
    n.command = (0., 0.)
    n.closing = n.handoff = False
    n.undock_goal = None
    n.stage = 'follow'
    n.state = base.FOLLOW
    n.standoff = .8
    n.frame_time = n.depth_time = 9.55
    n.rgb_time = n.scan_time = 10.
    n.clearance = 1.
    n.planner = Mock(cancelling=True)
    n.planner.poll.return_value = None
    n.planner.busy.return_value = False
    n.map_pose = Mock(return_value=(np.zeros(2), 0.))
    n.sighting = base.Sighting(9.55, 2., 0., 9)
    n.target_xy = (2., 0.)
    return n


def test_pause_cancel_reacquire(node):
    node._control()
    assert node.state == PAUSE
    node.planner.reset.assert_called_once()
    node._drive.assert_called_with(0., 0.)
    v4.time.monotonic.return_value = 10.3
    node.frame_time = 10.2
    node._control()
    assert node.state == PAUSE
    node.planner.cancelling = False
    node._control()
    assert node.state == base.FOLLOW and node.sighting is None and node.target_xy is None
    node._current_target = Mock()
    for hits in [1, 2, 3]:
        node.frame_time = 10.3 + hits * .1
        v4.time.monotonic.return_value = node.frame_time
        node._current_target.return_value = base.Sighting(node.frame_time, 2., 0., hits)
        node._control()
        assert node.planner.update.call_count == int(hits == 3)


def test_search_resume(node):
    node.state = base.SEARCH
    node.searched_angle = 2.
    node._search_step = Mock()
    node._control()
    node.planner.cancelling = False
    v4.time.monotonic.return_value = 10.35
    node.frame_time = 10.1
    node._control()
    assert node.state == base.SEARCH and node.searched_angle == 2.
    node._search_step.assert_not_called()


@pytest.mark.parametrize('condition', ['video', 'cancel', 'stop', 'scan', 'nav'])
def test_no_restart(node, condition):
    node._control()
    assert node.state == PAUSE
    node.planner.cancelling = condition == 'cancel'
    if condition == 'stop':
        node._on_event(SimpleNamespace(data='stop'))
    elif condition == 'scan':
        node.clearance = None
    elif condition == 'nav':
        node.map_pose.return_value = None
    else:
        v4.time.monotonic.return_value = node.scan_time = 12.
        if condition == 'cancel':
            node.frame_time = 11.95
    node._control()
    assert node.state == base.IDLE
    node.frame_time = v4.time.monotonic()
    node._control()
    assert node.state == base.IDLE
    node.planner.update.assert_not_called()
