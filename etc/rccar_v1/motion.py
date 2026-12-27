"""05 계산 실습 · 거리와 방향을 속도로 바꾸고, 라이다로 전진을 제한한다."""
import math

import numpy as np
from rcl_interfaces.msg import SetParametersResult

# 이름별로 (기본값, 최솟값, 최댓값). 기존 V4의 단위와 상한을 유지한다.
LIMITS = {
    'max_speed': (0.30, 0.0, 0.30),        # 전진 m/s
    'standoff': (0.80, 0.60, 4.0),         # 로봇 중심에서 목표까지 m
    'max_turn_speed': (0.40, 0.0, 1.0),    # 정렬 rad/s
    'search_turn_speed': (0.25, 0.0, 0.5),  # 탐색 rad/s
}


def validate_callback(parameters):
    for param in parameters:
        if param.name not in LIMITS:
            continue
        _, low, high = LIMITS[param.name]
        if not (type(param.value) is float and low <= param.value <= high and param.value > 0):
            return SetParametersResult(successful=False, reason=f'{param.name} 범위 오류')
    return SetParametersResult(successful=True)


def clearance(scan):
    # 3_4_a의 robot3 장착 방향. 라이다가 90도 돌아가 있고 중심보다 4cm 뒤에 있다.
    r = np.asarray(scan.ranges, dtype=float)
    angles = scan.angle_min + np.arange(r.size) * scan.angle_increment + math.pi / 2
    valid = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max) & (r > 0)
    if not np.any(valid & (np.cos(angles) > 0.94)):
        return None  # 앞쪽 측정이 전혀 없으면 빈 통로라고 판단하지 않는다.
    x = r[valid] * np.cos(angles[valid]) - 0.04
    y = r[valid] * np.sin(angles[valid])
    ahead = (x > 0) & (np.abs(y) <= 0.22) & (np.hypot(x, y) > 0.20)
    return float(x[ahead].min()) if ahead.any() else math.inf


def follow_speed(distance, angle, front, standoff, max_speed, max_turn_speed):
    # 화면 중앙에 맞출 때는 회전만 한다. 왼쪽이면 양수, 오른쪽이면 음수다.
    if front is None or front <= 0.45 or not all(map(math.isfinite, (distance, angle))):
        return 0.0, 0.0
    turn = max(-max_turn_speed, min(max_turn_speed, 1.5 * angle))
    if abs(angle) < 0.04:
        turn = 0.0  # 작은 좌우 떨림 제거
    if abs(angle) > 0.20:
        return 0.0, turn

    # 유지 거리 부근에서는 멈추고 기다린다. 차가 가까워져도 후진하지 않는다.
    error = distance - standoff
    if error <= 0.05:
        return 0.0, turn
    return min(max_speed, error, front - 0.45), turn


class TargetLock:
    """같은 ID가 연속 3회 확인되면 추종한다. 잠깐 가려지면 이전 ID를 기다린다."""

    def __init__(self):
        self.track_id = None
        self.hits = 0
        self.last_seen = -math.inf
        self.direction = 1.0

    def update(self, targets, now):
        if now - self.last_seen > 1.5:
            self.track_id = None
            self.hits = 0
        if self.track_id is None:
            # 여러 대가 있으면 거리가 확인된 가장 가까운 한 대부터 선택한다.
            candidates = [(pos[0], key) for key, pos in targets.items() if pos is not None]
            if candidates:
                self.track_id = min(candidates)[1]
        position = targets.get(self.track_id)
        if position is None:
            self.hits = 0
            return None
        self.last_seen = now
        self.hits += 1
        if abs(position[1]) > 0.04:
            self.direction = 1.0 if position[1] > 0 else -1.0
        return position if self.hits >= 3 else None
