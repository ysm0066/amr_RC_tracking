"""ROS 초기화 없이 Nav2 목표 갱신, 취소, 재탐색 순서를 확인한다."""
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from geometry_msgs.msg import PoseStamped
import follow_rccar_v3_3 as v3


@pytest.fixture
def goals(monkeypatch):
    monkeypatch.setattr(v3, 'ActionClient', Mock())
    monkeypatch.setattr(v3, 'time', Mock())
    v3.time.monotonic.return_value = 10.
    node = Mock()
    node.get_clock().now().to_msg.return_value = PoseStamped().header.stamp
    planner = v3.NavGoals(node)
    planner.grid = Mock()
    planner.client.send_goal_async.side_effect = lambda request: Future()
    planner.update(np.array([0., 0.]), np.array([2., 0.]), .8)
    return planner


def accept(goals):
    handle = SimpleNamespace(accepted=True, cancel_goal_async=Mock(),
                             get_result_async=Mock(return_value=Future()))
    goals.pending.set_result(handle)
    assert goals.poll() is None
    return handle


def test_goal_and_replace(goals):
    pose = goals.client.send_goal_async.call_args.args[0].pose
    assert pose.header.frame_id == 'map'
    assert pose.pose.position.x == pytest.approx(1.2)
    assert pose.pose.position.y == pytest.approx(0.)
    old = accept(goals)
    v3.time.monotonic.return_value = 10.4
    goals.update([0., 0.], np.array([2.3, 0.]), .8)
    v3.time.monotonic.return_value = 10.6
    goals.update([0., 0.], np.array([2.1, 0.]), .8)
    assert goals.client.send_goal_async.call_count == 1
    goals.update([0., 0.], np.array([2.3, 0.]), .8)
    assert goals.client.send_goal_async.call_count == 2
    current = accept(goals)
    old.get_result_async().set_result(SimpleNamespace(status=6))
    assert goals.poll() is None and goals.busy()
    current.get_result_async().set_result(SimpleNamespace(status=4))
    assert goals.poll() is None and not goals.busy()


@pytest.mark.parametrize('before_accept', [False, True])
def test_stop(goals, before_accept):
    if before_accept:
        goals.reset()
    handle = accept(goals)
    if not before_accept:
        goals.reset()
    handle.cancel_goal_async.assert_called_once()
    assert goals.cancelling
    handle.get_result_async().set_result(SimpleNamespace(status=5))
    assert goals.poll() is None and not goals.busy() and not goals.cancelling


def test_rejected(goals):
    goals.pending.set_result(SimpleNamespace(accepted=False))
    assert goals.poll() and not goals.busy()


def test_loss_and_search(goals):
    handle = accept(goals)
    node = Mock(planner=goals, search_start=0., standoff=.8, command=(0., 0.))
    node._current_target.return_value = v3.base.Sighting(10., 2., 0., 3)
    node.map_pose.return_value = np.zeros(2), 0.
    v3.NavFollower._follow_step(node)
    node._drive.assert_not_called()
    node._current_target.return_value = None
    node._is_lost.return_value = True
    v3.NavFollower._follow_step(node)
    node._start_search.assert_not_called()
    node._drive.assert_called_with(0., 0.)
    handle.get_result_async().set_result(SimpleNamespace(status=5))
    goals.poll()
    v3.NavFollower._follow_step(node)
    node._start_search.assert_called_once()
