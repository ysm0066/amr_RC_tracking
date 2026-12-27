"""실제 노드, 카메라, 액션 없이 V3.5의 자동 출동 순서를 검증한다."""
from types import SimpleNamespace
import time
from unittest.mock import Mock

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
import pytest

from rokey_pjt import webcam_to_pose as original
from rokey_pjt import webcam_to_pose_v3_5 as auto


@pytest.fixture
def nav(monkeypatch):
    n = auto.AutoNavigator.__new__(auto.AutoNavigator)
    n.stop_requested = n.transferred = False
    n.auto_follow = True
    n.standoff = 0.3
    n.latest = (1., 2.)
    n.grid = n.preview = object()
    n.initial_pose_received = True
    n.is_docked = n.test_docked = True
    n.follow_status = 'waiting'
    n.image_time = n.scan_time = n.status_time = time.monotonic()
    n.undock_result_future = Mock()
    n.undock_result_future.result.return_value.status = GoalStatus.STATUS_SUCCEEDED
    for name in ('info', 'get_logger', 'takeover', 'create_subscription', 'destroy_subscription',
                 'nav_to_pose_client', 'compute_path_to_pose_client', 'undock_action_client',
                 'waitUntilNav2Active', 'get_clock', 'check_target', 'wait_for_follower',
                 'getPath', 'stop_pub'):
        setattr(n, name, Mock())
    n.get_clock.return_value.now.return_value.to_msg.return_value = PoseStamped().header.stamp
    n.wait_for_position = Mock(return_value=(0., 0.))
    n.plan = Mock(return_value=PoseStamped())
    n.undock_send_goal = Mock(side_effect=lambda: setattr(n, 'is_docked', False))
    n.detected = Mock(return_value=False)
    n.goToPose = Mock(return_value=True)
    n.isTaskComplete = Mock(return_value=False)
    n.goal_handle = n.result_future = None

    def wait(condition, message, timeout=12):
        if n.is_docked is None:
            n.is_docked = n.test_docked
        if not condition():
            raise RuntimeError(message)

    n.wait_for = wait
    monkeypatch.setattr(original, 'free', lambda *args: True)
    monkeypatch.setattr(original, 'valid_path', lambda *args: True)
    return n


@pytest.mark.parametrize('docked', [True, False])
def test_dispatch(nav, docked):
    nav.is_docked = nav.test_docked = docked
    handle = Mock()

    def go(goal):
        nav.goal_handle = handle
        nav.result_future = Mock()
        nav.result_future.result.return_value.status = GoalStatus.STATUS_CANCELED
        nav.follow_status = 'detected'
        nav.follow_ready_time = time.monotonic()
        nav.detected.return_value = True
        return True

    nav.goToPose.side_effect = go
    nav.run()
    assert nav.undock_send_goal.call_count == int(docked)
    nav.goToPose.assert_called_once()
    handle.cancel_goal_async.assert_called_once()
    nav.takeover.call_async.assert_called_once()
    assert nav.transferred


@pytest.mark.parametrize('failure', ['stop', 'no_lock', 'scan', 'camera', 'service', 'wrong_map'])
def test_block_automatic_motion(nav, failure):
    if failure == 'stop':
        nav.stop_requested = True
    elif failure == 'no_lock':
        nav.latest = None
    elif failure == 'scan':
        nav.scan_time -= 3.
    elif failure == 'camera':
        nav.image_time -= 3.
    elif failure == 'service':
        nav.takeover.service_is_ready.return_value = False
    else:
        nav.check_target.side_effect = RuntimeError('지도 불일치')
    with pytest.raises(RuntimeError):
        nav.run()
    nav.undock_send_goal.assert_not_called()
    nav.goToPose.assert_not_called()


def test_detect_after_arrival(nav, monkeypatch):
    monkeypatch.setattr(original.WebcamNavigator, 'monitor_motion', lambda self: False)
    monkeypatch.setattr(auto.rclpy, 'spin_once', lambda *args, **kwargs: None)
    nav.is_docked = False
    nav.detected.return_value = True
    assert nav.monitor_motion() and nav.transferred
