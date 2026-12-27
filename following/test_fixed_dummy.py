from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import PointStamped, TransformStamped
import pytest
from tf2_ros import Buffer

from fixed_dummy import FixedDummy


def point(frame, x):
    msg = PointStamped()
    msg.header.frame_id = frame
    msg.point.x = x
    return msg


@pytest.fixture
def owner():
    node = Mock()
    node.tf_buffer = Buffer()
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'map', 'odom'
    tf.transform.translation.x = 1.
    node.tf_buffer.set_transform_static(tf, 'test')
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
