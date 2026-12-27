"""합성 영상과 TF로 거리 계산, 인계, 표적 유실을 확인한다. 주행 명령은 발행하지 않는다."""
from types import SimpleNamespace
from unittest.mock import Mock
import time

import cv2
import numpy as np
import pytest
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo, CompressedImage
from std_srvs.srv import Trigger

from v3_7 import follower, vision
from v3_7.dummy import FixedDummy
from v3_7.tracking import Tracker


@pytest.fixture
def camera():
    info = CameraInfo(width=100, height=100, k=[100., 0., 50., 0., 100., 50., 0., 0., 1.])
    info.header.frame_id = 'camera'
    return info


@pytest.mark.parametrize('header', [b'', bytes(12)])
def test_depth_and_projection(camera, header):
    depth = np.full((50, 50), 1000, np.uint16)
    msg = CompressedImage(format='16UC1; compressedDepth png')
    msg.data = header + cv2.imencode('.png', depth)[1].tobytes()
    distance, angle, xyz = vision.measure((50, 30, 70, 50), vision.decode_depth(msg), camera)
    assert xyz == pytest.approx((.1, -.1, 1.))
    assert angle < 0 and distance == pytest.approx(np.hypot(1, .1))
    msg.format = '32FC1; compressedDepth png'
    with pytest.raises(ValueError):
        vision.decode_depth(msg)


def test_model_classes():
    model = Mock()
    boxes = [SimpleNamespace(cls=[i], conf=[.8], xyxy=np.array([[i, 0, 20, 20]]))
             for i in (0, 1)]
    model.return_value = [SimpleNamespace(boxes=boxes)]
    cars, dummies = vision.detect(model, None, 0, 1, .6)
    assert len(cars) == len(dummies) == 1
    assert vision.detect(model, None, 0, None, .6) == (cars, [])
    assert model.call_args.kwargs['classes'] == [0]


@pytest.mark.parametrize('mode', ['ok', 'no_depth', 'no_tf', 'old'])
def test_dummy_projection(camera, mode):
    node = Mock(handoff=True)
    node.get_clock.return_value.now.return_value.to_msg.return_value = camera.header.stamp
    node.tracker = Tracker(node)
    for parent, child in [('map', 'odom'), ('odom', 'camera')]:
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = parent, child
        tf.transform.translation.x = 1.
        node.tracker.tf_buffer.set_transform_static(tf, 'test')
    if mode == 'no_tf':
        node.tracker.camera_to_odom = Mock(return_value=None)
    owner = FixedDummy(node)
    depth = np.full((50, 50), 0 if mode == 'no_depth' else 1000, np.uint16)
    owner.observe([(.9, (50, 30, 70, 50))], np.zeros((100, 100, 3), np.uint8),
                  depth, camera, camera.header, time.monotonic() - (mode == 'old'))
    if mode == 'ok':
        assert owner.xy == pytest.approx((2.1, -.1))
        assert owner.pub.publish.call_args.args[0].header.frame_id == 'map'
    else:
        assert owner.fault and owner.xy is None
        owner.pub.publish.assert_not_called()


def test_handoff_and_loss(camera):
    node = follower.NavFollower.__new__(follower.NavFollower)
    node.get_logger = Mock()
    node.create_subscription = Mock()
    node.tracker = Tracker(node)
    for parent, child in [('odom', 'camera'), ('odom', 'base_link')]:
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = parent, child
        node.tracker.tf_buffer.set_transform_static(tf, 'test')
    node.state = follower.IDLE
    node.dummy = None
    node.handoff = True
    node.handoff_stopped = node.closing = node.docked = False
    node.handoff_hits = 0
    node.last_detection = node.search_start = -np.inf
    node.clearance = 1.
    node.navigation_ready = Mock(return_value=True)
    node.planner = Mock()
    node.planner.busy.return_value = False
    now = time.monotonic()
    node.tracker.odom_time = node.dock_time = node.scan_time = node.frame_time = now
    car = [(.9, 2., 0., (2., 0., 0.))]
    for i, status in enumerate(['ready', 'ready', 'detected']):
        node.update_target(car, now-.2+i*.1, camera.header)
        assert node.handoff_status() == status
    assert node.takeover_callback(None, Trigger.Response()).success
    assert node.state == follower.FOLLOW
    for i in range(4):
        node.update_target([], now+i*.01, camera.header)
    assert node.tracker.current_target() is None
    assert not node.tracker.lost(node.search_start)
    node.tracker.sighting = node.tracker.sighting._replace(time=now-2.)
    assert node.tracker.lost(node.search_start)
