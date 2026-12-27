"""라이다와 카메라의 수신 상태를 확인하고 로봇 전방의 빈 거리를 계산한다."""
import math

import numpy as np

CORRIDOR_HALF_WIDTH_M = 0.22  # 로봇이 지나갈 통로 폭의 절반 (로봇 반지름 약 0.17 m + 여유)
ROBOT_RADIUS_M = 0.2        # 이보다 가까운 라이다 점은 로봇 자신의 기둥으로 본다
LIDAR_YAW_RAD = math.pi / 2  # 라이다는 로봇에 90도 돌아간 채 달려 있다
LIDAR_X_M = -0.04           # 라이다는 로봇 중심보다 4 cm 뒤에 있다

SIGHTING_TIMEOUT_S = 0.4    # 관측 유효 시간이다. 처리 영상 자체가 늦어지면 PAUSE로 전환한다.
SENSOR_TIMEOUT_S = 1.0      # 이 시간 동안 데이터가 안 오면 센서가 끊긴 것으로 본다


# 레이저 광선마다 거리와 각도를 로봇 기준으로 바꿔 진행 통로에 걸리는 점을 찾는다.
def front_clearance_m(ranges, angle_min, angle_increment):
    """라이다 값에서 로봇이 지나갈 통로 안의 가장 가까운 앞쪽 물체까지 거리를 구한다."""
    ranges = np.asarray(ranges, dtype=np.float32)
    # 라이다 각도에 장착 각도를 더해 로봇 기준(앞이 +x, 왼쪽이 +y)으로 바꾼다.
    angles = angle_min + angle_increment * np.arange(ranges.size) + LIDAR_YAW_RAD
    valid = np.isfinite(ranges) & (ranges > 0.0)
    # 전방 데이터가 모두 무효인 경우 빈 통로로 판단하지 않는다.
    if not np.any(valid & (np.cos(angles) > 0.7)):
        return None
    x = ranges[valid] * np.cos(angles[valid]) + LIDAR_X_M
    y = ranges[valid] * np.sin(angles[valid])
    ahead = (x > 0.0) & (np.abs(y) < CORRIDOR_HALF_WIDTH_M) & (np.hypot(x, y) > ROBOT_RADIUS_M)
    return float(x[ahead].min()) if ahead.any() else math.inf


# 동기화와 좌표계 검사는 앞선 영상 처리 단계에서 한다. 여기서는 처리 영상과 개별 입력의 지연을 구별한다.
def sensor_error(now, frame, rgb, depth, scan, clearance):
    # 실패 원인을 분리한다. 벽이 가까울 때는 유효한 거리값이 있으므로 여기에 해당하지 않는다.
    if now - scan > SENSOR_TIMEOUT_S:
        return f'라이다 scan 지연 {now-scan:.2f}초'
    if clearance is None:
        return '전방 라이다 유효값 없음'
    if now - frame > SIGHTING_TIMEOUT_S:
        if now - rgb > SIGHTING_TIMEOUT_S:
            return f'RGB 지연 {now-rgb:.2f}초'
        if now - depth > SIGHTING_TIMEOUT_S:
            return f'압축 Depth 지연 {now-depth:.2f}초'
        return f'RGB-D 동기화·복원·추론 결과 지연 {now-frame:.2f}초'
    return ''
