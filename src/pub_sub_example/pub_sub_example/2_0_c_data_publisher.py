"""
[2_0_c] 데이터 퍼블리셔

1초마다 번호가 붙은 문자열을 /data 토픽으로 보내는 노드.
ROS2 퍼블리셔의 가장 기본 형태라서 이 파일부터 읽는 것을 추천한다.

    [data_publisher] --/data--> [data_subscriber]

실행:
    ros2 run pub_sub_example data_publisher
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class DataPublisher(Node):

    def __init__(self):
        # 'data_publisher' 가 `ros2 node list` 에 보이는 노드 이름이 된다.
        super().__init__('data_publisher')

        # 퍼블리셔 생성: (메시지 타입, 토픽 이름, 큐 크기)
        self.publisher = self.create_publisher(String, '/data', 10)

        # 1.0초마다 timer_callback 을 자동으로 호출한다.
        self.timer = self.create_timer(1.0, self.timer_callback)
        self.count = 0
data_publisher
    def timer_callback(self):
        """메시지를 하나 만들어서 보낸다."""
        msg = String()
        # String 메시지는 실제 내용을 data 라는 칸에 담는다.
        # (`ros2 interface show std_msgs/msg/String` 으로 구조를 볼 수 있다)
        msg.data = f'Hello ROS2: {self.count}'

        self.publisher.publish(msg)
        self.get_logger().info(f'보냄: "{msg.data}"')
        self.count += 1


def main(args=None):
    rclpy.init(args=args)      # ROS2 통신 시작
    node = DataPublisher()
    try:
        rclpy.spin(node)       # 종료될 때까지 콜백(타이머)을 계속 처리
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                   # Ctrl+C 는 정상 종료이므로 에러로 보지 않는다
    finally:
        node.destroy_node()
        rclpy.try_shutdown()   # ROS2 통신 종료 (이미 종료됐으면 그냥 넘어감)


if __name__ == '__main__':
    main()
