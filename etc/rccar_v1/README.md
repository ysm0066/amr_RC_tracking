# TurtleBot4 RC카 추종 실습 V1

`to_students`의 2_4_g, 2_4_h, 2_4_i, 3_3_b_ts와 기존 3_4_a를 참고해 단계별로 나눴다. 각 단계는 **한 번에 하나씩** 실행한다. 다음 단계는 이전 단계를 실행해 두지 않아도 된다. Nav2나 지도, 고정 웹캠은 사용하지 않는다.

## 준비

이 PC에서는 터미널마다 아래 환경을 사용한다. 파이썬 파일을 직접 실행하므로 추가 빌드는 필요 없다.

```bash
cd ~/rokey_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source ~/venvs/rokey_venv/bin/activate
```

모델은 `etc/yolo26n_v3_best.pt`다. 다른 PC로 옮길 때는 가중치 파일과 `etc/rccar_v1` 폴더를 같은 구조로 복사한다. 추적에 필요한 lap이 없으면 활성화한 가상환경에서 `python3 -m pip install 'lap>=0.5.12'`를 실행한다.

| 입력 | 확인할 사항 |
|---|---|
| `/robot3/oakd/rgb/image_raw/compressed` | 원본 RGB와 YOLO 입력은 모두 704×704 |
| `/robot3/oakd/stereo/image_raw/compressedDepth` | RGB에 정렬된 16UC1 PNG, mm 단위 |
| `/robot3/oakd/rgb/camera_info` | RGB와 동일한 해상도·광학 프레임, 유효한 초점거리와 주점 |
| `/robot3/tf`, `/robot3/tf_static` | 04부터 카메라와 base_link의 변환 필요 |
| `/robot3/scan`, `/robot3/dock_status`, `/robot3/undock` | 05의 전방 거리, 도킹 상태, 언도킹 액션 |

서로 다른 해상도를 강제로 늘리면 거리 계산이 틀어질 수 있다. 다른 크기의 RGB가 들어오면 실제 크기를 로그에 표시하고 처리를 중단한다. 이 코드는 카메라 드라이버 설정을 변경하지 않는다.

## 01~04 · 정지 상태에서 확인

각 명령을 따로 실행하고 Q 또는 Esc로 종료한다. 검출 결과는 구독자가 있을 때 `/robot3/follow_detection/compressed`에도 발행된다.

```bash
# 01. RCcar와 dummy의 박스와 신뢰도
python3 etc/rccar_v1/detect.py --ros-args -r __ns:=/robot3

# 02. 한 대를 천천히 좌우로 옮길 때 ID가 유지되는지 확인
python3 etc/rccar_v1/track.py --ros-args -r __ns:=/robot3

# 03. 왼쪽 RGB의 차와 오른쪽 깊이 영상에서 차의 실제 윤곽이 겹치는지 확인
python3 etc/rccar_v1/depth.py --ros-args -r __ns:=/robot3

# 04. 로봇 중심에서 본 거리와 방향 확인
python3 etc/rccar_v1/target_tf.py --ros-args -r __ns:=/robot3
```

- 01~02는 RCcar와 dummy를 모두 표시한다. 03부터는 RCcar만 추적한다. ID는 추적기가 이번 실행에서 부여한 번호다. 차량을 오래 가리면 같은 차에도 새 번호가 생길 수 있다.
- 03의 초록색 사각형은 양쪽에 같은 위치로 그린다. **깊이 영상 속 물체 윤곽이 실제로 사각형 안에 있는지** 살펴본다. Z는 카메라 정면 깊이다. 04의 base는 로봇 중심부터 측정 지점까지의 수평 거리다. 차가 왼쪽이면 각도가 양수, 오른쪽이면 음수여야 한다.
- 04는 `/robot3/rccar/point_base`에 촬영 시각의 PointStamped를 발행한다. 로봇 기준 좌표를 확인하는 용도이며 주행 목표를 보내지 않는다.
- 촬영하려면 다른 터미널에서 `python3 etc/record_demo_v1.py track --seconds 20`을 실행하고 해당 실습 창을 클릭한다.

## 05 · 실제 추종

다른 주행 노드와 V3·V4는 종료한다. 라이다가 낮은 물체를 놓칠 수 있으므로 주변 공간과 비상 정지 수단을 확인한다. 03과 04를 점검한 뒤 터미널 A에서 아래 명령을 실행한다.

```bash
python3 etc/rccar_v1/follow.py --ros-args -r __ns:=/robot3 -p aligned:=true
```

터미널 B에서 필요할 때 한 명령씩 실행한다. **start를 보내면 도킹 상태에 따라 언도킹하거나 바로 탐색한다.**

```bash
ros2 topic pub --once --keep-alive 3 /robot3/follow_event std_msgs/msg/String "{data: start}"
```

정지하려면 다음 명령을 사용한다. 프로그램 창에서 Q를 눌러도 종료된다.

```bash
ros2 topic pub --once --keep-alive 3 /robot3/follow_event std_msgs/msg/String "{data: stop}"
```

| 화면 표시 | 동작 |
|---|---|
| IDLE / UNDOCK | 시작 대기 / 언도킹 액션 대기 |
| SEARCH | 정면에 여유가 있을 때 제자리 탐색. 누적 회전 명령이 약 1.25바퀴를 넘으면 종료 |
| WAIT | 같은 ID를 3회 확인하는 중이거나 위치가 불확실해서 정지 |
| ALIGN | 약 11.5도 이상 벗어나면 우선 회전 |
| FOLLOW | 차가 멀면 접근하고 거리가 줄면 감속 |
| HOLD | 유지 거리 또는 전방 장애물 때문에 정지. 차가 다시 멀어지면 조건을 확인하고 재개 |

차가 사라지면 즉시 전진을 멈추고 약 1.5초 동안 기존 ID를 기다린다. 계속 보이지 않으면 마지막으로 보인 방향부터 탐색한다. 영상·라이다·도킹 상태가 끊기거나 TF 변환에 실패하면 대기로 돌아간다. 원인을 해결하고 다시 start를 보낸다.

### 주행 중 조절

```bash
ros2 param set /robot3/rccar_follow_v1 max_speed 0.2
ros2 param set /robot3/rccar_follow_v1 standoff 0.9
ros2 param set /robot3/rccar_follow_v1 max_turn_speed 0.35
ros2 param set /robot3/rccar_follow_v1 search_turn_speed 0.2
```

기본값은 각각 0.30 m/s, 0.80 m, 0.40 rad/s, 0.25 rad/s다. standoff는 로봇 중심과 검출된 지점 사이의 수평 거리다. 더 가까워지면 후진하지 않고 기다린다.

## 코드 읽는 순서

`detect.py` → `track.py` → `depth.py` → `target_tf.py` → `motion.py` → `follow.py` 순서로 읽는다. 공통 영상 수신과 큐, 스레드, 화면 처리는 `camera.py`에 있다.

`python3 -m pytest -q etc/rccar_v1`으로 센서 계산과 추종 규칙을 점검할 수 있다. 시험은 실제 로봇에 명령을 보내지 않는다.
