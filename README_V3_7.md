# TurtleBot4 RC카 V3.7 실행 가이드

[하나의 launch](rccar_v3_7.launch.py)에서 `mode`를 고르면 필요한 프로그램만 시작한다. 아래 명령은 팀의 `/robot3` 기준이다. 실기 V3.5와 같은 기능 구성은 **auto**, 고정 더미까지 쓰는 구성은 **full**이다.

> **자동 출발 주의**　`approach`, `auto`, `full`은 차가 이미 화면에 있으면 준비 직후 언도킹·주행할 수 있다. 모드 생략 시 기존 V3.7과 같은 **full**이다. 먼저 차를 보정 영역 밖에 두고 도크 앞과 이동 공간을 확보한다. 중지용 터미널과 물리적 정지 수단을 준비한다. 다른 버전, 키보드 조종, RViz 주행 목표와 동시에 사용하지 않는다.

## 1. 어떤 모드를 선택할까?

| mode | 실행하는 V3.7 프로그램 | 필요한 외부 환경 | 시작과 종료 |
|---|---|---|---|
| `webcam` | webcam | 웹캠과 보정 파일 | RC카 고정 위치와 마커 확인. R로 재측정, Q로 종료 |
| `detect` | follower | OAK-D | RGB·깊이·검출 확인. 주행 명령 없음 |
| `turn` | follower | 로봇 센서와 TF, 도크 밖 | start 후 제자리 탐색·방향 정렬. 언도킹과 전진 없음 |
| `follow` | follower | 로봇 센서, Localization, 일반 Nav2 | start 후 필요시 언도킹, 탐색 후 추종. 웹캠 불필요 |
| `approach` | webcam, approach | 웹캠, 라이다, Localization, 일반 Nav2 | 자동 출발해 고정점 근처에 도착하면 종료. OAK-D 인계 없음 |
| `auto` | webcam, follower, approach | 양쪽 카메라, Localization, 일반 Nav2 | 자동 접근 → OAK-D 추종 → 유실 시 탐색 |
| `full` | webcam, follower, approach | auto 환경에 더미용 Nav2 적용 | auto 기능에 고정 더미 인식과 비용지도 반영 추가 |

일반 Nav2도 기존 라이다 장애물 처리를 사용한다. `full`은 영상에서 검출한 고정 더미 한 개를 추가로 반영한다. launch는 프로젝트 노드만 선택한다. 외부 Localization, RViz와 Nav2는 아래처럼 별도 실행한다.

## 2. 터미널 준비

**모든 터미널**에서 먼저 실행한다. 다른 로봇을 쓰면 도메인과 네임스페이스, 서비스와 토픽 이름을 함께 맞춘다.

```bash
cd ~/rokey_ws
source /opt/ros/jazzy/setup.bash
source ~/turtlebot4_ws/install/setup.bash
export ROS_DOMAIN_ID=3
```

**중지용 터미널**에 아래 명령을 준비한다. 이동을 중단할 때 실행하고 바퀴가 멈췄는지 확인한다. 남아 있는 V3.7 launch는 Ctrl+C로 종료한다. 통신이 끊기거나 충돌 위험이 있으면 물리적 정지 수단을 사용한다.

```bash
ros2 topic pub --once --keep-alive 3 /robot3/follow_event std_msgs/msg/String "{data: stop}"
```

**webcam, detect, turn**은 아래 Nav2 준비를 건너뛰고 3절로 간다. 웹캠 보정은 2번 장치 640×480 기준이다. [장비와 지도 보정](README_V3_6.md#prepare)을 확인한다.

**follow, approach, auto, full**은 먼저 다음 세 터미널을 준비한다. 이미 같은 구성으로 실행 중이면 중복 실행하지 않는다.

터미널 1에서 Localization을 실행한다.

```bash
ros2 launch turtlebot4_navigation localization.launch.py namespace:=/robot3 map:="$PWD/maps/turtlebot_map2.yaml"
```

터미널 2에서 RViz를 열고 2D Pose Estimate로 실제 위치와 방향을 지정한다. 레이저 점이 지도 벽에 맞는지 확인한다.

```bash
python3 rviz_v3_6.py --namespace /robot3
```

터미널 3에서는 **아래 둘 중 하나**를 선택한다. follow, approach, auto는 일반 Nav2를 사용한다.

```bash
ros2 launch turtlebot4_navigation nav2.launch.py namespace:=/robot3
```

full은 [최초 플러그인 빌드와 설정 생성](README_V3_6.md#7-고정-더미-회피와-rviz-확인) 후 다음을 사용한다. 기존 YAML 양쪽에 `dummy_layer_v3_6::DummyLayer`가 있으면 재사용한다. 네임스페이스를 바꿨다면 YAML의 더미 토픽도 맞춰야 한다.

```bash
source ~/rokey_ws/install/local_setup.bash
ros2 launch turtlebot4_navigation nav2.launch.py namespace:=/robot3 params_file:="$PWD/install/nav2_dummy_v3_6.yaml"
```

## 3. V3.7 실행

실행 터미널에서 2절 공통 설정 후 가상환경을 활성화한다.

```bash
source ~/venvs/rokey_venv/bin/activate
```

아래에서 **한 줄만** 골라 실행한다. 처음에는 webcam과 detect를 한 번씩 실행해 보정 위치와 RGB·깊이 측정 영역의 정렬을 눈으로 확인하고 각 창을 Q로 닫는다. `aligned:=true`는 정렬을 확인했다는 설정이며 자동 교정 기능은 없다.

```bash
# 카메라 점검
ros2 launch ./rccar_v3_7.launch.py mode:=webcam
ros2 launch ./rccar_v3_7.launch.py mode:=detect

# 수동 시작 대기
ros2 launch ./rccar_v3_7.launch.py mode:=turn
ros2 launch ./rccar_v3_7.launch.py mode:=follow

# 웹캠 감지 후 자동 출발
ros2 launch ./rccar_v3_7.launch.py mode:=approach
ros2 launch ./rccar_v3_7.launch.py mode:=auto
ros2 launch ./rccar_v3_7.launch.py mode:=full
```

**turn과 follow에서만** 준비가 끝난 뒤 별도 터미널에서 시작 명령을 보낸다. follow는 이미 차가 보이지 않아도 탐색을 시작할 수 있다.

```bash
ros2 topic pub --once --keep-alive 3 /robot3/follow_event std_msgs/msg/String "{data: start}"
```

**approach**에서는 차를 끝까지 고정한다. 접근 반경이 0.60 m 미만이면 도착 뒤 조건에 따라 최대 25 cm를 추가로 저속 직진할 수 있다. 처리 영상이나 인계 서비스를 기다리지 않고 직접 라이다 신호를 검사한다. **auto와 full**에서는 최초 위치를 고정한 뒤 `OAK-D 추종 시작` 메시지를 확인하고 차를 천천히 움직인다. 이때 접근 프로세스만 종료되는 것이 정상이다. 중간에 stop을 보내면 접근 중단으로 종료 코드 1이 표시될 수 있다.

모드를 바꾸려면 기존 launch를 먼저 종료한다. 일반 Nav2와 더미용 Nav2 사이를 전환할 때는 터미널 3도 교체한다. full을 다시 시작할 때는 마지막 발행 후 기본 8초가 지나 이전 더미가 지도에서 사라졌는지 확인한다.

## 4. 파라미터 조절

기본값에서 바꿀 항목만 명령 끝에 붙인다. 거리 단위는 m, 회전 속도는 rad/s다.

```bash
ros2 launch ./rccar_v3_7.launch.py mode:=auto namespace:=/robot3 \
  approach_distance:=0.4 follow_distance:=1.0 search_turns:=2 \
  search_turn_speed:=0.20 max_turn_speed:=0.35 confidence:=0.7 show:=true
```

| 인자 | 기본값 | 하는 일 |
|---|---|---|
| `mode` | full | 1절의 7가지 구성 중 선택 |
| `namespace` | /robot3 | 모든 실행 노드에 적용할 로봇 이름 공간 |
| `approach_distance` | 0.3 | 접근 목표 반경 0.30~2.0. approach, auto, full에 적용 |
| `follow_distance` | 0.8 | 추종 유지 거리 0.60~4.0. follow, auto, full에 적용 |
| `search_turns` | 3 | 탐색 한도 0 초과 3 이하. 1.5처럼 소수 가능 |
| `search_turn_speed` | 0.25 | 탐색 회전 속도 0 초과 0.5 이하 |
| `max_turn_speed` | 0.4 | 표적 방향 정렬 회전 상한 0 초과 1 이하 |
| `confidence` | 0.6 | 실행 중인 두 카메라의 공통 YOLO 신뢰도 기준 0 초과 1 이하 |
| `show` | true | false면 영상 창만 숨긴다. 인식과 주행은 유지된다. 창이 없을 때는 터미널에서 종료한다. |
| `dummy_avoidance` | mode | 이전 명령 호환용. mode 생략 시 false는 auto, true는 full이다. 명시한 모드와 충돌하면 실행을 거부한다. |

탐색·정렬 설정은 turn, follow, auto, full에 적용한다. Nav2의 전진 속도와 경로 평가 가중치는 외부 Nav2 설정에서 관리한다. `--show-args`와 테스트는 노드를 구동하지 않는다.

```bash
ros2 launch ./rccar_v3_7.launch.py --show-args
python3 -B -m pytest -q -p no:cacheprovider v3_7/tests
```

## 5. 코드 읽는 순서

[실행 파일](rccar_v3_7.launch.py)의 `setup`에서 모드별 프로그램을 선택한다. auto와 full에서 아래 세 프로그램이 나란히 시작한다. 실행 순서와 제어권을 받는 순서는 다르다. V3.7의 세 노드는 이전 버전의 추종·접근 클래스를 상속하지 않는다.

| 설명할 질문 | 읽을 함수 | 확인할 결과 |
|---|---|---|
| 웹캠이 언제 출동 위치를 정하나? | [webcam.py](v3_7/webcam.py)에서 `camera_callback → detect → update_position → marker_callback` | 보정 영역 안에서 한 대씩 5회 연속 검출하고 모든 점이 중앙값에서 5 cm 이내면 위치를 고정한다. |
| 처음 누가 주행하나? | [approach.py](v3_7/approach.py)에서 `run → prepare → checked_goal → approach` | 지도와 초기 자세, 도킹 상태를 검사한다. 필요하면 언도킹하고 기본 설정에서는 차에서 0.30 m 떨어진 후보를 계획한 뒤 출발 직전에 재검사한다. |
| 어떻게 제어권을 넘기나? | [approach.py](v3_7/approach.py)의 `monitor_motion → start_follow`와 [follower.py](v3_7/follower.py)의 `takeover_callback` | 접근 중에는 Nav2 액션의 실제 종료를 기다린다. 추종 노드가 새 관측과 준비 상태를 다시 확인하고 승인한다. |
| 움직이는 차를 어떻게 따라가나? | [follower.py](v3_7/follower.py)의 `synced_callback → process_frame → update_target`과 `control_callback → _follow_step` | 영상 타이머는 위치를 기억하고 제어 타이머는 그 위치를 읽는다. 전진 주행은 Nav2가 맡고 직접 속도 명령은 정지와 회전에 쓴다. |

### 수업 예제와 연결하기

- Day 2의 `2_4_e_yolo_publisher_wc.py`에서 한 프레임을 처리하던 부분이 웹캠의 `camera_callback`이다. 검출한 상자 중심을 [호모그래피](homography_calibration.py)로 변환한다. 더미는 바닥에 닿는 위치를 추정하기 위해 하단 중앙을 사용한다.
- Day 3의 `3_3_d_depth_to_nav_goal_ts.py`처럼 RGB와 깊이 영상을 시각으로 짝짓는다. [vision.py](v3_7/vision.py)의 `measure`에서 상자 가운데 영역의 깊이 중앙값과 카메라 내부 파라미터로 3차원 점을 계산한다. [tracking.py](v3_7/tracking.py)는 촬영 시점의 점을 odom에 보관하고 현재 base_link 기준으로 거리와 방향을 구한다.
- Day 3의 `3_1_a_nav_to_pose.py`처럼 접근 노드는 TurtleBot4Navigator를 쓴다. 움직이는 차는 목표를 바꿔야 하므로 [navigation.py](v3_7/navigation.py)의 `NavGoals.update`가 비동기로 요청하고 `poll`이 수락과 종료를 확인한다.
- [dummy.py](v3_7/dummy.py)의 `FixedDummy.accept`는 두 카메라가 보낸 첫 유효 map 좌표 한 점만 채택한다. 0.1초마다 발행해 [Nav2 플러그인](src/dummy_layer_v3_6/dummy_layer.cpp)이 전역·지역 비용지도에 반영한다. [sensors.py](v3_7/sensors.py)는 전방 라이다 유효값과 영상 지연을 구분한다.

### 발표할 때 구분할 조건

- **위치 고정과 인계**　웹캠의 LOCKED는 최초 좌표가 정해졌다는 뜻이다. OAK-D에서 거리와 TF가 유효한 RC카를 연속 3회 감지해야 인계를 요청할 수 있다. `follow_status`는 상태 토픽, `follow_takeover`는 승인 응답을 받는 서비스다.
- **접근과 추종**　auto와 full은 접근 도착 뒤 최대 3초간 재확인하며, 조건을 만족하면 최대 25 cm를 저속 직진 보정한다. 기본 추종 목표 거리는 0.80 m다. 유지 거리에 0.05 m를 더한 거리 이내(기본 0.85 m)에서는 전진을 멈추고 방향을 맞출 수 있다. 같은 반경에서 목표 갱신은 최소 0.5초 간격과 차 이동량 0.20 m를 함께 본다. 설정 거리는 차체 간격과 다르다.
- **시야 이탈과 영상 지연**　차가 연속 4회 이상 빠지고 유실 시간 1.5초를 넘기면 기존 목표 종료 후 탐색한다. 기본 탐색 한도는 회전 명령 누적 기준 3바퀴다. 처리 영상이 0.4초 넘게 늦으면 PAUSE로 정지한다. 2초 안에 영상 복구와 목표 취소가 모두 확인돼야 새 관측을 받는다.
- **더미와 RC카**　더미는 한 개이며 정지해 있다고 가정한다. 웹캠이 더미 후보를 보냈다면 고정점과 전역 비용지도 해당 칸의 값 100을 기다린다. 더미를 전혀 보지 못했을 때에는 RC카만으로 출발할 수 있다. 잘못 고정하면 정지 후 재시작한다. 이 레이어는 언도킹과 직접 회전의 회피를 담당하지 않는다.
