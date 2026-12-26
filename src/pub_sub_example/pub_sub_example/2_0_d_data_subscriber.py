"""
[2_0_d] 데이터 서브스크라이버

/data 토픽의 문자열을 받아 터미널에 출력하는 노드.
2_0_c_data_publisher.py 와 짝이다.

실행 (2_0_c 를 켠 뒤 다른 터미널에서):
    ros2 run pub_sub_example data_subscriber
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class DataSubscriber(Node):

    def __init__(self):
        super().__init__('data_subscriber')

        # 서브스크라이버 생성: (메시지 타입, 토픽 이름, 받았을 때 부를 함수, 큐 크기)
        # 메시지 타입과 토픽 이름이 퍼블리셔와 똑같아야 연결된다.
        self.subscription = self.create_subscription(
            String, '/data', self.data_callback, 10)

        self.get_logger().info('/data 메시지를 기다리는 중...')

    def data_callback(self, msg):
        """메시지가 도착할 때마다 ROS 가 자동으로 호출한다. msg 가 받은 메시지다."""
        self.get_logger().info(f'받음: "{msg.data}"')


def main(args=None):
    rclpy.init(args=args)
    node = DataSubscriber()
    try:
        rclpy.spin(node)       # 메시지가 올 때마다 data_callback 실행
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
