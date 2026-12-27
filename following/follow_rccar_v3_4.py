#!/usr/bin/env python3
# 실행 순서 · V3.5는 이 파일의 main에서 시작하고 V3.6은 자식 클래스에서 이 제어를 호출한다.
# _control에서 영상 지연을 처리하고, 정상 추종이면 V3.3의 _follow_step을 호출한다.
"""V3.4 · 탐색·추종 중 영상 일시 지연은 정지 후 자동 회복한다.

python3 following/follow_rccar_v3_4.py --ros-args -r __ns:=/robot3 -p stage:=follow -p aligned:=true -p search_turns:=3
Localization과 Nav2는 외부에서 준비한다. follow_event start로 시작하고 stop으로 종료한다.
주행 속도는 Nav2 설정을 따른다. 이전 버전과 동시에 실행하지 않는다.
"""
import signal
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions

import follow_rccar_v3_1 as base
from follow_rccar_v3_3 import NavFollower as NavFollowerV33

PAUSE = 'PAUSE'
PAUSE_LIMIT_S = 2.0


# 같은 함수 이름이 여러 파일에 있으면 현재 클래스부터 찾는다. super()는 상속 순서에서 다음 구현을 호출한다.
class NavFollower(NavFollowerV33):
    def __init__(self):
        super().__init__()
        self.get_logger().info('V3.4 · 영상 지연 시 PAUSE · 2초 내 회복 시 자동 재확인')

    # 영상 지연은 표적이 사라졌다는 증거가 아니다. 회전 탐색을 시작하지 않고 움직임과 목표를 멈춘다.
    def pause_video(self, now):
        self.previous_state = self.state
        self.state = PAUSE
        self.pause_time = now
        self.route_state = PAUSE
        self._drive(0., 0.)
        if self.planner:
            self.planner.reset()
        self.get_logger().warn(f'{self.sensor_issue() or "영상 지연"} · PAUSE, 자동 회복 대기')

    # 회복 첫 영상은 연결 확인에 쓰고 그 이후의 새 관측으로 다시 판단한다.
    def resume_video(self, now):
        # PAUSE 동안 들어온 프레임은 영상 복구 판단에만 쓰고 이전 목표는 폐기한다.
        self.sighting = self.target_xy = None
        self.misses = 0
        self.search_start = now
        self.route_state = 'RECHECK'
        self.state = self.previous_state
        self.get_logger().info('영상 회복 · 새 영상에서 RC카 재확인 중')

    # 매 주기 먼저 센서와 항법 상태를 검사하고 액션 결과를 확인한 다음 상태별 동작을 선택한다.
    def _control(self):
        # 시작 대기, 언도킹, stop, 종료 처리는 기존 동작을 유지한다.
        if self.closing or self.state not in (base.SEARCH, base.FOLLOW, PAUSE):
            return super()._control()

        now = time.monotonic()
        if now - self.scan_time > base.SENSOR_TIMEOUT_S or self.clearance is None:
            self._finish(self.sensor_issue() + ' · 정지(IDLE)')
            return
        if not self.navigation_ready():
            self._finish('Nav2·비용지도 또는 위치 TF 끊김 · 정지(IDLE)')
            return

        stale = now - self.frame_time > base.SIGHTING_TIMEOUT_S
        if stale and self.state != PAUSE:
            self.pause_video(now)

        if self.planner:
            try:
                error = self.planner.poll()
            except Exception as exc:
                self._finish(f'Nav2 응답 오류 · 주행 종료 확인 필요 · {exc}')
                return
            if error:
                self._finish(error)
                return

        # 영상이 돌아왔어도 취소 중이면 기존 목표가 살아 있을 수 있다. 두 조건을 모두 확인한 후 재개한다.
        cancelling = self.planner is not None and self.planner.cancelling
        if self.state == PAUSE:
            self._drive(0., 0.)
            # 취소 결과가 늦어져도 2초 제한은 계속 적용한다.
            if now - self.pause_time >= PAUSE_LIMIT_S:
                restart = '' if self.handoff else ' · 회복 후 start 필요'
                self._finish('영상 또는 주행 취소 대기 2초 초과 · 정지(IDLE)' + restart)
            elif not stale and self.frame_time > self.pause_time and not cancelling:
                self.resume_video(now)
            return

        if cancelling or self.frame_time < self.search_start:
            self._drive(0., 0.)
        elif self.state == base.SEARCH:
            self._search_step()
        else:
            self._follow_step()

    # 복구 직후의 대기 시간을 유실 시간으로 오인하지 않게 하고 부모의 연속 누락 조건도 적용한다.
    def _is_lost(self):
        # 복구 직후에는 새로 관찰할 시간을 준 뒤 기존 유실 조건을 적용한다.
        return (time.monotonic() - self.search_start > base.LOST_TIMEOUT_S
                and super()._is_lost())

# 인식과 제어 콜백을 따로 처리할 수 있도록 실행기를 구성한다. 실제 처리 FPS는 타이머 설정과 다를 수 있다.
def main():
    args = sys.argv + ['--ros-args', '-r', '__node:=follow_rccar_v3_4']
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    executor = MultiThreadedExecutor(num_threads=3)
    title = 'RCcar V3.4 | NavigateToPose | Q / ESC'
    node = None
    try:
        node = NavFollower()
        executor.add_node(node)
        if node.show:
            cv2.namedWindow(title, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(title, 1120, 480)
            waiting = np.zeros((480, 1120, 3), np.uint8)
            cv2.putText(waiting, 'Waiting for RGB + compressedDepth ...', (35, 240),
                        0, 1, (0, 220, 255), 2)
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.02)
            if node.show:
                fresh = node.view is not None and time.monotonic() - node.frame_time < 1.
                cv2.imshow(title, node.view if fresh else waiting)
                if (cv2.waitKey(1) & 255 in (27, ord('q'), ord('Q'))
                        or cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        if node and rclpy.ok() and node.cmd_pub is not None:
            node.closing = True
            # 타이머가 취소 결과를 처리할 때까지 executor를 유지한다.
            end = time.monotonic() + 0.6
            while time.monotonic() < end or (node.planner and node.planner.busy()):
                executor.spin_once(timeout_sec=0.02)
                if time.monotonic() > end + 5.:
                    node.get_logger().error('Nav2 종료 미확인! 로봇 정지 확인 및 RViz Cancel 필요')
                    break
        executor.shutdown()
        if node:
            node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
