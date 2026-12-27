"""웹캠 위치 고정 후 외부 Nav2에 접근을 요청하고 OAK-D 추종으로 넘긴다."""
import math
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, LaserScan

if __package__:
    from .webcam_to_pose import WebcamNavigator
else:
    from webcam_to_pose import WebcamNavigator


# 실행 순서 · V3.5와 V3.6 모두 main → AutoNavigator.run → WebcamNavigator.run을 거친다.
# AutoNavigator는 기존 WebcamNavigator의 계획·인계 코드를 물려받아 자동 출동에 필요한 부분만 바꾼다.
class AutoNavigator(WebcamNavigator):
    def __init__(self):
        super().__init__()
        self.transferred = False
        self.status_time = self.image_time = self.scan_time = -math.inf

    def follow_status_callback(self, msg):
        super().follow_status_callback(msg)
        self.status_time = time.monotonic()

    # ROS 시각으로 메시지가 얼마나 오래됐는지 구한 뒤 대기시간 계산에 쓰는 단조 시계로 옮긴다.
    def capture_time(self, msg):
        delta = self.get_clock().now() - Time.from_msg(msg.header.stamp)
        return time.monotonic() - abs(delta.nanoseconds) / 1e9

    def image_callback(self, msg):
        if msg.data:
            self.image_time = self.capture_time(msg)

    def scan_callback(self, msg):
        valid = any(math.isfinite(r) and msg.range_min <= r <= msg.range_max
                    for r in msg.ranges)
        self.scan_time = self.capture_time(msg) if valid else -math.inf

    # 도킹 중에는 waiting이 정상일 수 있다. 언도킹 전에 실제 처리 영상과 유효한 scan까지 들어오는지 본다.
    # 원본 RGB를 받더라도 깊이 복원이나 동기화가 실패하면 처리 영상은 없을 수 있다.
    def dock_sensors_ready(self):
        # 도킹 중 handoff의 정상 상태는 waiting이다. ready는 언도킹 뒤에 확인한다.
        now = time.monotonic()
        return (self.follow_status == 'waiting' and now - self.status_time < 1.
                and self.takeover.service_is_ready()
                and now - self.image_time < 0.4 and now - self.scan_time < 1.)

    # 이 파일의 run에서 웹캠 이벤트를 기다린 뒤 부모 파일 webcam_to_pose.py의 run으로 들어간다.
    # 부모가 self.confirm()이나 self.undock()을 호출하면 이 클래스가 다시 정의한 함수가 실행된다.
    def run(self):
        if not self.auto_follow:
            raise RuntimeError('자동 출동에는 auto_follow:=true가 필요합니다.')
        self.info('V3.5 · 웹캠 RC카 위치 고정 대기 · 감지 후 자동 출동')
        # 기존 12초 제한은 지도 등 준비 상태에만 적용한다. 차가 없을 때는 계속 대기한다.
        self.wait_for(lambda: self.latest is not None, '웹캠 대기 종료', math.inf)
        self.check_stop()
        super().run()
        if not self.transferred:
            raise RuntimeError('고정점 접근 종료 · OAK-D 연속 감지 미확인, 자동 추종 미시작')

    # 부모가 서비스 승인을 확인한 후에만 transferred가 참이 된다. 요청을 보낸 사실만으로 성공 처리하지 않는다.
    def start_follow(self):
        super().start_follow()
        self.transferred = True

    # 자동 모드에서는 사람이 키를 누를 때까지 멈추지 않는다. 따라서 실행 전에 주변과 정지 수단을 확인한다.
    def confirm(self, key, message):
        # 부모 run()의 u/g 입력 대신 상태를 검사한다. 지도와 경로 재검사는 그대로 유지한다.
        self.check_stop()
        if key == 'u':
            if self.is_docked is not True:
                raise RuntimeError('도킹 상태 변경 · 출동 중단')
            self.info('자동 언도킹 준비 · 도킹 상태 및 센서 재확인')
        elif key == 'g':
            if self.is_docked is not False:
                raise RuntimeError('언도킹 상태 확인 실패')
            self.info('자동 접근 · 출발 직전 경로 재검사')
        else:
            raise RuntimeError('알 수 없는 승인 단계')
        self.check_stop()
        return True

    # 임시 구독으로 출발 직전의 센서를 검사한다. finally는 검사 중 예외가 발생해도 구독을 정리한다.
    def undock(self):
        # 시작 직전 새 도킹 상태를 받고, 언도킹 중에도 stop을 처리한다.
        image = self.create_subscription(CompressedImage, 'follow_detection/compressed',
                                         self.image_callback, qos_profile_sensor_data)
        scan = self.create_subscription(LaserScan, 'scan', self.scan_callback,
                                        qos_profile_sensor_data)
        try:
            self.is_docked = None
            self.wait_for(lambda: self.is_docked is not None, '도킹 상태 재확인 실패', 3)
            self.wait_for(self.dock_sensors_ready, 'OAK-D 처리 영상·scan·handoff 확인 실패', 15)
            self.check_target()
            self.wait_for_position()
            self.wait_for(self.dock_sensors_ready, '언도킹 직전 센서 지연', 2)
            self.check_stop()
            if self.is_docked is not True or self.latest != self.target:
                raise RuntimeError('도킹 상태 또는 웹캠 목표 변경')
        finally:
            self.destroy_subscription(image)
            self.destroy_subscription(scan)
        self.info('자동 언도킹 시작')
        self.undock_send_goal()
        self.check_stop()
        if self.undock_result_future is None:
            raise RuntimeError('언도킹 요청 거절')
        self.wait_for(self.undock_result_future.done, '언도킹 시간 초과', 30)
        self.undock_status = self.undock_result_future.result().status
        self.check_stop()

    # 부모가 이동 중 인계를 못 하고 정상 도착했을 때 정지 상태로 다시 본다.
    # 아직 한 번도 인계되지 않았으므로 추종 중 유실에 쓰는 회전 탐색과는 다른 단계다.
    def monitor_motion(self):
        # 접근 완료 직후에도 연속 검출을 확보할 시간을 준다. 정지 상태에서만 기다린다.
        if super().monitor_motion():
            return True
        self.info('접근 구간 완료 · 정지 상태에서 최대 3초간 OAK-D 재확인')
        end = time.monotonic() + 3.
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            self.check_stop()
            if self.detected():
                self.start_follow()
                return True
        self.wait_for_follower()
        if self.detected():
            self.start_follow()
            return True
        return False


# TF 토픽을 상대 이름으로 바꿔 해당 로봇의 좌표 변환을 수신한다.
def main():
    args = sys.argv + ['--ros-args', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static']
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = AutoNavigator()
    try:
        node.run()
        return 0
    except (RuntimeError, KeyboardInterrupt) as error:
        node.get_logger().warn(str(error) or '사용자 중단')
        return 1
    finally:
        try:
            if node.result_future is not None and not node.result_future.done():
                node.cancelTask()
            if node.undock_result_future is not None and not node.undock_result_future.done():
                future = node.undock_goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, future, timeout_sec=2)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
