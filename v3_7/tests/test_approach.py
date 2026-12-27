"""실제 노드, 카메라, 액션 없이 V3.7의 자동 출동 순서를 검증한다."""
import time
from unittest.mock import Mock

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
import pytest

from nav2_simple_commander.robot_navigator import TaskResult
from v3_7 import approach


@pytest.fixture
def nav(monkeypatch):
    n = approach.AutoNavigator.__new__(approach.AutoNavigator)
    n.stop_requested = n.transferred = False
    n.auto_follow = True
    n.approach_only = False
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
                 'waitUntilNav2Active', 'get_clock', 'check_target', 'wait_for_motion_ready',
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
    monkeypatch.setattr(approach, 'free', lambda *args: True)
    monkeypatch.setattr(approach, 'valid_path', lambda *args: True)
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
    nav.isTaskComplete.return_value = True
    nav.getResult = Mock(return_value=TaskResult.SUCCEEDED)
    monkeypatch.setattr(approach.rclpy, 'spin_once', lambda *args, **kwargs: None)
    nav.is_docked = False
    nav.detected.side_effect = [False, True]
    assert nav.monitor_motion() and nav.transferred


@pytest.mark.parametrize('failure', ['aborted', 'timeout', 'denied'])
def test_takeover_failure(nav, failure):
    # 취소 요청을 보냈어도 접근이 끝났다는 응답과 추종 서비스의 승인이 모두 필요하다.
    nav.is_docked = False
    nav.follow_status = 'detected'
    nav.follow_ready_time = time.monotonic()
    nav.detected.return_value = True
    nav.goal_handle = Mock()
    nav.result_future = Mock()
    nav.result_future.done.return_value = failure != 'timeout'
    nav.result_future.result.return_value.status = (
        GoalStatus.STATUS_ABORTED if failure == 'aborted' else GoalStatus.STATUS_CANCELED)
    nav.takeover.call_async.return_value.result.return_value.success = False
    nav.takeover.call_async.return_value.result.return_value.message = '감지 중단'
    with pytest.raises(RuntimeError):
        nav.monitor_motion()
    assert not nav.transferred
    nav.goal_handle.cancel_goal_async.assert_called_once()
    if failure == 'denied':
        assert nav.stop_pub.publish.call_args.args[0].data == 'stop'
    else:
        nav.takeover.call_async.assert_not_called()


def standalone(nav):
    # 추종 상태와 처리 영상이 없어도 웹캠과 라이다만으로 접근하는 모드다.
    nav.auto_follow = False
    nav.approach_only = True
    nav.follow_status = ''
    nav.image_time = -float('inf')
    del nav.wait_for_motion_ready, nav.detected
    nav.standoff = .6
    nav.isTaskComplete.side_effect = [False, True]
    nav.getResult = Mock(return_value=TaskResult.SUCCEEDED)
    return nav


@pytest.mark.parametrize('docked', [False, True])
def test_approach_only(nav, docked):
    standalone(nav)
    nav.is_docked = nav.test_docked = docked
    nav.run()
    assert nav.undock_send_goal.call_count == int(docked)
    nav.goToPose.assert_called_once()
    nav.takeover.call_async.assert_not_called()
    assert not nav.transferred


@pytest.mark.parametrize('failure', ['stop', 'scan', 'scan_in_motion', 'no_mode', 'two_modes'])
def test_approach_abort(nav, failure):
    standalone(nav)
    if failure == 'stop':
        nav.follow_event_callback(Mock(data='stop'))
    elif failure == 'scan':
        nav.scan_time -= 2
    elif failure == 'scan_in_motion':
        def lose_scan(goal):
            nav.scan_time -= 2
            return True
        nav.goToPose.side_effect = lose_scan
    elif failure == 'no_mode':
        nav.approach_only = False
    else:
        nav.auto_follow = True
    with pytest.raises(RuntimeError):
        nav.run()
    assert nav.goToPose.call_count == int(failure == 'scan_in_motion')
    nav.takeover.call_async.assert_not_called()


def test_default_approach_correction(nav):
    # 차의 고정점은 (1, 2)다. 40 cm에서 한 번 10 cm를 보정한 뒤 30 cm에서 끝낸다.
    standalone(nav)
    nav.standoff = .30
    nav.is_docked = False
    nav.target = nav.latest
    nav.robot_yaw = 0.
    nav.grid = Mock()
    nav.grid.info.resolution = .05
    nav.wait_for_position.side_effect = [(.6, 2.), (.7, 2.)]
    nav.drive_on_heading_client = Mock()
    nav.driveOnHeading = Mock(return_value=True)
    nav.isTaskComplete.side_effect = [True, True]
    nav.approach(PoseStamped())
    nav.driveOnHeading.assert_called_once_with(dist=pytest.approx(.1), speed=.04, time_allowance=10)
    nav.takeover.call_async.assert_not_called()
