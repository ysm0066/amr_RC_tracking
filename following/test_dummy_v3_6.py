from types import SimpleNamespace as NS
from unittest.mock import Mock
import time

from geometry_msgs.msg import TransformStamped
import numpy as np
import pytest
from std_msgs.msg import Header

from follow_rccar_v3_6 import NavFollower


# 모델과 ROS 초기화를 생략한 모의 객체다. FixedDummy를 붙이지 않아 여기서는 odom 발행 경로를 검사한다.
def follower():
    node = NavFollower.__new__(NavFollower)
    node.dummy_id, node.class_id = 1, 0
    node.dummy_fault = False
    node.get_logger = Mock()
    node.stage = 'handoff'
    node.min_confidence = .6
    node.dummy_pub = Mock()
    return node


def test_class_split():
    node = follower()
    boxes = [NS(cls=[i], conf=[.8], xyxy=np.array([[i, 0, 20, 20]])) for i in (0, 1)]
    node.model = Mock(return_value=[NS(boxes=boxes)])
    cars, dummies = node._run_yolo(None)
    assert len(cars) == len(dummies) == 1
    assert cars[0][1][0] == 0 and dummies[0][1][0] == 1
    node.dummy_id = None
    assert node._run_yolo(None) == (cars, [])
    assert node.model.call_args.kwargs['classes'] == [0]


@pytest.mark.parametrize('mode', ['ok', 'no_depth', 'no_tf', 'old'])
def test_projection(mode):
    node = follower()
    tf = TransformStamped()
    tf.transform.translation.x = 1.
    node._camera_to_odom = Mock(return_value=None if mode == 'no_tf' else tf)
    info = NS(width=100, height=100, k=[100, 0, 50, 0, 100, 50])
    depth = np.full((50, 50), 0 if mode == 'no_depth' else 1000, np.uint16)
    node._publish_dummies([(.9, (50, 30, 70, 50))], np.zeros((100, 100, 3), np.uint8),
                          depth, info, Header(), time.monotonic() - (mode == 'old'))
    if mode == 'ok':
        point = node.dummy_pub.publish.call_args.args[0]
        assert point.header.frame_id == 'odom'
        assert (point.point.x, point.point.y) == pytest.approx((1.1, -.1))
    else:
        node.dummy_pub.publish.assert_not_called()
        assert node.handoff_status() == 'stopped'


# 구독자가 처음부터 부족한 경우와 두 구독자가 연결된 뒤 하나가 끊긴 경우를 비교한다.
def test_connections():
    node = follower()
    node.get_namespace = lambda: '/robot3'
    readers = [NS(node_namespace='/robot3/'+name, node_name=name)
               for name in ['global_costmap', 'local_costmap']]
    node.get_subscriptions_info_by_topic = lambda topic: readers
    local = readers.pop()
    assert node.handoff_status() == 'blocked'
    readers.append(local)
    assert node.dummy_ready()
    readers.pop()
    assert node.handoff_status() == 'stopped'
