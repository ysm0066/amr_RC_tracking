from unittest.mock import Mock

from geometry_msgs.msg import PointStamped, TransformStamped
import pytest
from tf2_ros import Buffer

from v3_7.dummy import FixedDummy


def point(frame, x):
    msg = PointStamped()
    msg.header.frame_id = frame
    msg.point.x = x
    return msg


@pytest.fixture
def owner():
    node = Mock()
    node.tracker.tf_buffer = Buffer()
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'map', 'odom'
    tf.transform.translation.x = 1.
    node.tracker.tf_buffer.set_transform_static(tf, 'test')
    node.age.return_value = .01
    node.get_clock.return_value.now.return_value.to_msg.return_value = PointStamped().header.stamp
    return FixedDummy(node)


# odom의 x=1 m가 map의 x=2 m가 되도록 설정했다. 어느 카메라가 먼저 와도 이후 관측으로 덮어쓰지 않아야 한다.
@pytest.mark.parametrize('first', ['webcam', 'oak'])
def test_first_valid_point_wins(owner, first):
    if first == 'webcam':
        owner.webcam(point('map', 2.))
    else:
        assert owner.oak(point('odom', 1.))
    owner.webcam(point('map', 3.))
    owner.oak(point('odom', 5.))
    owner.publish()
    assert owner.xy == (2., 0.)
    assert owner.pub.publish.call_count == 2
    for call in owner.pub.publish.call_args_list:
        msg = call.args[0]
        assert msg.header.frame_id == 'map'
        assert msg.point.x == 2. and msg.point.y == 0.


def test_invalid_observation_does_not_lock(owner):
    owner.webcam(point('odom', 2.))
    owner.webcam(point('map', float('nan')))
    owner.node.age.return_value = 1.
    owner.webcam(point('map', 2.))
    assert not owner.oak(point('unknown', 2.))
    owner.publish()
    assert owner.xy is None
    owner.pub.publish.assert_not_called()


def test_disconnect_after_ready(owner):
    # 두 구독자가 모두 확인된 뒤의 단절은 다시 연결돼도 오류로 남는다.
    readers = [Mock(node_namespace='/robot3/' + name, node_name=name)
               for name in ['global_costmap', 'local_costmap']]
    owner.node.get_namespace.return_value = '/robot3'
    owner.node.get_subscriptions_info_by_topic.return_value = readers
    local = readers.pop()
    assert not owner.ready() and not owner.fault
    readers.append(local)
    assert owner.ready()
    readers.pop()
    assert not owner.ready() and owner.fault
    readers.append(local)
    assert not owner.ready()
