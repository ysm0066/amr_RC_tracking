# homework

import time  # 구독자 연결을 얼마나 기다렸는지 측정해요.

import rclpy  # Python에서 ROS 2 노드를 만들고 실행해요.
# AudioNote는 음표 하나, AudioNoteVector는 여러 음표를 담는 악보에 해당해요.
from irobot_create_msgs.msg import AudioNote, AudioNoteVector
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


# ROS 2의 Node를 상속해 경고음 발행과 타이머 관리를 한곳에 모아요.
class BeepNode(Node):
    """구독자가 연결되면 경고음을 네 번 발행하고 종료해요."""

    REPEAT_COUNT = 4
    REST_SECONDS = 0.8

    def __init__(self):
        super().__init__('beep_node')

        # 2. 네임스페이스가 /robot3이면 cmd_audio의 전체 이름은 /robot3/cmd_audio예요.
        # 마지막 인자 10은 퍼블리셔가 보관할 최근 메시지 수(QoS 깊이)예요.
        self.publisher = self.create_publisher(AudioNoteVector, 'cmd_audio', 10)
        self.sound = self.create_sound()
        # 각 음표의 초와 나노초를 초 단위로 합산해 한 묶음의 예상 재생 시간을 구해요.
        self.play_seconds = sum(
            note.max_runtime.sec + note.max_runtime.nanosec / 1_000_000_000
            for note in self.sound.notes
        )
        self.count = 0
        # None은 실행 중, 0은 정상 종료, 1은 구독자 연결 시간 초과를 뜻해요.
        self.exit_code = None

        # 4. 타이머가 0.1초마다 구독자 수를 확인해요. 10초가 지나도 없으면 종료해요.
        self.get_logger().info(f'{self.publisher.topic_name} 구독자 연결 대기 중')
        self.start = time.monotonic()
        # 시스템 시각이 바뀌어도 대기 간격이 유지되도록 단조 시계를 사용해요.
        self.timer_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.1, self.check_connection, clock=self.timer_clock)

    # self.create_sound()를 호출하면 Python이 현재 노드를 self로 전달해요.
    def create_sound(self):
        # 3. 삐(880Hz) → 뽀(440Hz) → 삐 → 뽀 순서로 음을 하나씩 담아요.
        # 로봇이 이 명령을 받으면 재생 중인 연주를 중단하고 새 악보를 재생해요.
        sound = AudioNoteVector()
        sound.append = False

        # 아래는 나비야의 (주파수, 박자) 예시예요. 현재 연주에는 사용하지 않아요.
        # melody = [
        # 나비야
        # (784, 1), (659, 1), (659, 2),

        # 나비야
        # (698, 1), (587, 1), (587, 2),

        # 이리 날아
        # (523, 1), (587, 1), (659, 1), (698, 1),

        # 오너라
        # (784, 1), (784, 1), (784, 2),
        # ]

        # 매번 새 음표를 만들어 악보의 notes 목록 끝에 추가해요.
        for hz in [880, 440, 880, 440]:
            note = AudioNote()
            note.frequency = hz                     # 음의 높낮이
            note.max_runtime.nanosec = 800_000_000  # 한 음에 0.8초
            sound.notes.append(note)

        # 완성한 악보를 반환해요. 실제 발행은 publish_sound()에서 해요.
        return sound

    def schedule(self, seconds, callback):
        """기존 타이머를 교체해 다음 단계의 실행 시점을 정해요."""
        # ROS 2 타이머는 반복 실행되므로 이전 타이머를 없애 중복 호출을 막아요.
        self.destroy_timer(self.timer)
        self.timer = self.create_timer(seconds, callback, clock=self.timer_clock)

    def check_connection(self):
        if self.publisher.get_subscription_count() == 0:
            if time.monotonic() - self.start >= 10:
                self.get_logger().error('구독자가 없어요. 로봇 연결과 토픽 이름을 확인하세요.')
                self.exit_code = 1
            return

        # 구독자가 중계 노드일 수도 있어 첫 발행 전 1초의 여유를 둬요.
        # 구독자 수만으로는 로봇의 수신 준비 여부를 알 수 없어요.
        self.get_logger().info('구독자 연결 확인. 1초 뒤에 첫 경고음을 보냅니다.')
        self.schedule(1.0, self.publish_sound)

    def publish_sound(self):
        # 5. 콜백이 실행될 때마다 발행 직전의 ROS 시각을 기록하고 악보 한 장을 보내요.
        self.sound.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(self.sound)
        self.count += 1
        self.get_logger().info(f'삐뽀삐뽀 발행 ({self.count}/{self.REPEAT_COUNT})')

        if self.count < self.REPEAT_COUNT:
            # publish()는 연주 완료를 기다리지 않으므로 예상 재생 시간에 휴식 시간을 더해요.
            # 현재 설정에서는 0.8초 × 4음 + 휴식 0.8초 = 발행 간격 4초예요.
            self.schedule(self.play_seconds + self.REST_SECONDS, self.publish_sound)
        else:
            # 마지막에는 휴식 없이 예상 재생 시간(현재 3.2초)이 지나면 종료해요.
            self.schedule(self.play_seconds, self.finish)

    def finish(self):
        self.exit_code = 0


def main(args=None):
    # 1. ROS 2를 시작하고 경고음을 보낼 노드를 만들어요.
    rclpy.init(args=args)
    node = None
    try:
        node = BeepNode()
        # spin_once()로 콜백을 하나씩 처리하고, 종료 코드가 정해지면 반복을 끝내요.
        while rclpy.ok() and node.exit_code is None:
            rclpy.spin_once(node)
        return node.exit_code
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl+C를 누르거나 외부에서 ROS 2 컨텍스트를 종료하면 발행을 멈춰요.
        print('경고음 발행을 중지합니다.')
    finally:
        # 6. 도중에 중지해도 노드와 ROS 2 통신을 정리해요.
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
