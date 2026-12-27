"""실제 ROS 통신이나 속도 발행 없이 전환 순서를 확인한다."""

from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock
import time

from action_msgs.msg import GoalStatus
from nav2_simple_commander.robot_navigator import TaskResult
import pytest

from rokey_pjt.webcam_to_pose import WebcamNavigator


@pytest.fixture
def nav():
    node = Mock(auto_follow=True, stop_requested=False, follow_status='detected',
                follow_ready_time=time.monotonic(), result_future=Future())
    node.check_stop = lambda: WebcamNavigator.check_stop(node)
    node.detected = lambda: WebcamNavigator.detected(node)
    node.isTaskComplete.side_effect = [False, True]
    node.getResult.return_value = TaskResult.SUCCEEDED
    return node


def test_wait_for_terminal_result(nav):
    def wait_for(done, message, timeout):
        nav.goal_handle.cancel_goal_async.assert_called_once()
        nav.start_follow.assert_not_called()
        assert not done()
        nav.result_future.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED))
        assert done()

    nav.wait_for.side_effect = wait_for
    assert WebcamNavigator.monitor_motion(nav)
    nav.start_follow.assert_called_once()


def test_no_detection_keeps_navigation(nav):
    nav.follow_status = 'ready'
    assert not WebcamNavigator.monitor_motion(nav)
    nav.goal_handle.cancel_goal_async.assert_not_called()
    nav.start_follow.assert_not_called()


@pytest.mark.parametrize('reason', ['stop', 'aborted', 'timeout', 'disconnected'])
def test_no_takeover_after_failure(nav, reason):
    if reason == 'stop':
        nav.stop_requested = True
    elif reason == 'aborted':
        nav.result_future.set_result(SimpleNamespace(status=GoalStatus.STATUS_ABORTED))
    elif reason == 'timeout':
        nav.wait_for.side_effect = RuntimeError('timeout')
    else:
        nav.follow_ready_time -= 3.0
    with pytest.raises(RuntimeError):
        WebcamNavigator.monitor_motion(nav)
    nav.start_follow.assert_not_called()


def test_detection_lost_during_cancel(nav):
    nav.is_docked = False
    nav.takeover.service_is_ready.return_value = True
    nav.takeover.call_async.return_value.result.return_value = SimpleNamespace(
        success=False, message='RC카 감지 중단')
    with pytest.raises(RuntimeError, match='감지 중단'):
        WebcamNavigator.start_follow(nav)
    assert nav.stop_pub.publish.call_args.args[0].data == 'stop'
