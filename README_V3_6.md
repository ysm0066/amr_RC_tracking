# TurtleBot4 RC카 자동 출동과 추종 · V3.6

[기존 V3.5](README_V3_5.md)와 실행 파일을 분리했습니다. V3.6은 V3.5의 접근 노드와 V3.4의 제어 코드를 재사용합니다. 두 버전을 동시에 실행하지 마세요.

고정 웹캠으로 **처음 갈 위치**를 정하고, TurtleBot4가 RC카를 직접 발견하면 **로봇 카메라로 움직이는 차**를 따라갑니다. 처음 실험할 때는 테이프 중앙에 차를 놓고 `OAK-D 추종 시작`을 확인한 뒤 차를 천천히 움직여 보세요.

> **자동 출발 주의**　터미널 4를 실행할 때 웹캠에 차가 이미 보이면 준비가 끝나는 즉시 언도킹하고 이동할 수 있습니다. 별도의 승인 입력이 없습니다. 먼저 이동 공간을 비우고 물리적 정지 수단과 [정지 명령](#stop)을 준비하세요.

[준비](#prepare) · [터미널별 실행](#run) · [정지와 재시작](#stop) · [작동 원리](#how) · [웹캠 보정](#calibration) · [문제 해결](#debug)

<a id="prepare"></a>
## 1. 실행 전 준비

Ubuntu 24.04, ROS 2 Jazzy, `~/rokey_ws`, 로봇 `/robot3` 기준입니다. 팀 PC의 ROS 도메인은 3입니다. 다른 PC에서는 로봇과 도메인, DDS 통신 설정, 시각을 맞추고 실제 설치 경로를 사용하세요.

| 준비물 | 확인할 내용 |
|---|---|
| TurtleBot4 | 전원, 도크 앞 여유 공간, OAK-D, LiDAR, 네트워크 연결 |
| 고정 웹캠 | 2번 장치, 640 × 480, 바닥의 60 × 60 cm 테이프 네 모서리와 보정 위치 일치 |
| 고정 웹캠 모델 | `~/rokey_ws/yolo26s_default_best.pt` |
| OAK-D 모델 | `~/rokey_ws/etc/yolo26n_v3_best.pt` |
| 지도 | [설정](maps/turtlebot_map2.yaml), [지도 이미지](maps/turtlebot_map2.pgm), [웹캠 보정값](maps/turtlebot_map2_homography_2.yaml) |

두 모델은 팀에서 별도로 받으세요. 클래스 이름은 대소문자를 구분하는 `RCcar`입니다. 새 PC에서는 [기본 환경 설치](README.md#1-처음-준비할-것)를 참고하고 TurtleBot4 Navigation, Viz, Nav2 Simple Commander도 준비하세요. V3.6는 저장소의 Python 파일을 직접 실행하므로 폴더 구조를 유지하세요.

### 모든 터미널에서 먼저 실행

```bash
cd ~/rokey_ws
source /opt/ros/jazzy/setup.bash
source ~/turtlebot4_ws/install/setup.bash
export ROS_DOMAIN_ID=3
```

### 처음 사용하는 PC에서 확인

```bash
ros2 pkg prefix turtlebot4_navigation
ros2 pkg prefix turtlebot4_viz
ros2 pkg prefix nav2_simple_commander
ls -lh yolo26s_default_best.pt etc/yolo26n_v3_best.pt
ros2 topic list | grep '^/robot3/'
ros2 action list | grep '/robot3/undock'
```

영상 처리에는 팀 가상환경을 사용합니다. 아래 경로 대신 저장소 안에 가상환경을 만들었다면 `source .venv/bin/activate`를 사용하세요.

**처음에는 주행 없이 두 카메라를 따로 확인합니다.** 터미널 4를 실행하기 전에 아래 명령을 하나씩 실행하고 각각 Q로 닫으세요.

```bash
source ~/venvs/rokey_venv/bin/activate
python3 webcam_rccar_marker_v3_6.py --ros-args -r __ns:=/robot3
python3 following/follow_rccar_v3_6.py --ros-args -r __ns:=/robot3 -p stage:=detect
```

- 웹캠에서 테이프와 보정선이 겹치는지, 차를 중앙에 놓았을 때 빨간 점과 지도 위치가 맞는지 확인합니다. 어긋나면 [다시 보정](#calibration)하세요.
- OAK-D에서 차를 움직여 RGB 검출 박스와 깊이 측정 영역이 같은 대상을 가리키는지 확인합니다. V3.6의 `aligned:=true`는 정렬을 확인했다는 설정입니다. 잘못된 정렬을 자동 교정하지 않습니다.

<a id="run"></a>
## 2. 터미널 4개로 실행

각 터미널에 1절 공통 설정을 적용하고 순서대로 실행합니다. 터미널 1~3이 정상 동작 중이면 그대로 둡니다. V3.6는 팀에서 만든 세 프로그램만 묶어 실행합니다.

### 터미널 1 · Localization

```bash
ros2 launch turtlebot4_navigation localization.launch.py \
  namespace:=/robot3 map:="$HOME/rokey_ws/maps/turtlebot_map2.yaml"
```

저장된 지도를 사용하므로 별도 SLAM 매핑 노드를 실행하지 않습니다.

### 터미널 2 · RViz

```bash
python3 rviz_v3_6.py --namespace /robot3
```

1. Fixed Frame을 `map`으로 설정합니다.
2. **2D Pose Estimate**로 실제 로봇의 위치와 앞 방향을 지정합니다. 화면의 레이저 점이 지도 벽과 겹쳐야 합니다.
3. **Initial target and fixed dummy**에 빨간 구(웹캠 최초 RC카 위치)와 주황 원기둥(더미)이 표시됩니다. 둘 다 map에 고정됩니다. 최초 위치는 0.30 m 접근 후보점과 다릅니다. 움직이는 RC카는 표시하지 않습니다. 기존 RViz를 유지하면 **Add → MarkerArray**에서 `/robot3/webcam_markers`를 추가하세요.

### 터미널 3 · Navigation

**고정 더미 회피가 기본**입니다. 처음에는 7절에서 플러그인을 빌드하고 전용 YAML을 준비하세요. V3.5용 일반 Nav2와 별도로 실행하세요.

```bash
source ~/rokey_ws/install/local_setup.bash
ros2 launch turtlebot4_navigation nav2.launch.py namespace:=/robot3 \
  params_file:="$HOME/rokey_ws/install/nav2_dummy_v3_6.yaml"
```

Nav2가 준비될 때까지 기다립니다. RViz에서 별도 목표를 보내거나 키보드 조종, 이전 버전의 추종 노드를 동시에 실행하지 마세요.

### 터미널 4 · V3.6 자동 출동

**테이프 안에서 RC카를 빼고** 웹캠 미리보기와 보정 창을 닫습니다. [정지용 터미널](#stop)을 준비한 후 실행하세요.

```bash
source ~/venvs/rokey_venv/bin/activate
ros2 launch ./rccar_v3_6.launch.py namespace:=/robot3
```

| 팀원이 할 일 | 화면과 로그에서 확인할 내용 |
|---|---|
| 차를 테이프 중앙에 놓고 그대로 둡니다. | 웹캠에 `LOCKED`, 빨간 점, 지도 좌표가 나옵니다. 이후 검출 박스가 사라지는 것은 정상입니다. |
| 도크 앞과 이동 경로를 지켜봅니다. | 도킹 상태면 `자동 언도킹 시작`이 나옵니다. 이미 도크 밖이면 이 단계를 건너뜁니다. |
| 로봇이 차 쪽으로 이동하는지 봅니다. | `접근 목표`는 계획한 위치이고 `Navigating to goal`은 주행 요청입니다. 출발 전에 차가 보이면 바로 추종으로 넘어갈 수도 있습니다. |
| **`OAK-D 추종 시작` 이후** 차를 천천히 움직입니다. | 로봇이 새 추종 목표를 보내고 실제로 따라가는지 확인합니다. 차를 멈췄을 때 로봇도 접근을 멈추는지 봅니다. |

V3.6에서는 `u`, `g`, `follow_event start` 입력이 필요 없습니다. [V3.4 수동 실행 가이드](TEAM_GUIDE_V3_4.md)의 웹캠·추종·접근 명령을 추가로 실행하지 마세요.

<a id="stop"></a>
## 3. 중간 정지와 재시작

공통 설정을 적용한 **별도 터미널**에 아래 명령을 준비하고, 정지할 때 실행합니다.

```bash
ros2 topic pub --once --keep-alive 3 /robot3/follow_event std_msgs/msg/String "{data: stop}"
```

1. 접근 또는 추종 중지 요청을 보낸 뒤 실제 바퀴가 멈췄는지 확인합니다. 통신 장애나 충돌 위험이 있으면 소프트웨어 응답을 기다리지 말고 로봇의 물리적 정지 수단을 사용하세요.
2. 터미널 4가 남아 있으면 **Ctrl+C**로 종료합니다. 추종 창의 **Q**도 통합 실행을 종료합니다. 터미널 1~3은 독립적으로 유지됩니다.
3. 다시 실행할 때는 차를 영역 밖으로 옮기고 기존 목표와 프로그램이 끝났는지 확인합니다. RViz 위치가 맞으면 터미널 4만 다시 실행합니다. 종료 후 자동으로 도크에 복귀하지 않습니다.

<a id="how"></a>
## 4. 두 카메라가 역할을 넘기는 방식

```mermaid
flowchart TD
    A["고정 웹캠에서 RC카 한 대 감지"] --> B["바운딩 박스 중심을 map 좌표로 변환하고 고정"]
    B --> C["지도와 센서 상태 확인 · 도킹 중이면 언도킹"]
    C --> D["접근 경로 검사"]
    D --> E{"OAK-D에서 이미 감지했나?"}
    E -->|예| H["추종 전환 요청"]
    E -->|아니요| F["Nav2로 고정 좌표 근처까지 접근"]
    F -->|이동 중 감지| G["접근 취소 후 종료 확인"]
    G --> H
    F -->|도착| I["정지 상태에서 최대 3초 재확인"]
    I -->|감지| H
    I -->|미감지| J["추가 접근 조건 검사 · 끝까지 미감지 시 종료"]
    H -->|전환 성공| K["OAK-D로 위치 갱신 · Nav2 추종"]
    K -->|시야에서 사라짐| L["추종 목표 취소 후 회전 탐색"]
    L -->|재발견| K
    L -->|탐색 한도 도달| M["정지"]
```

### 웹캠이 기억하는 위치와 로봇이 따라가는 위치

- **최초 위치**　영역 안에 한 대가 5프레임 연속 검출되고 각 좌표가 중앙값에서 5 cm 이내이면 중앙값을 고정합니다. 더미가 아직 미확정이면 더미만 최대 5 Hz로 추가 검사하고 둘 다 고정되면 추론을 멈춥니다. 빨간 점은 차가 움직여도 따라가지 않습니다.
- **접근 목표**　고정 좌표에서 **0.30 m** 떨어진 접근 후보를 검사합니다. Nav2 도착 후 조건에 따라 최대 25 cm 저속 직진 보정이 있을 수 있습니다. 지도 여유가 부족하면 보정을 중단합니다.
- **추종 전환**　OAK-D의 704 × 704 압축 RGB와 압축 깊이 영상을 동기화하고 거리와 TF를 확인합니다. 유효한 연속 감지 3회가 필요합니다. 접근 중이면 기존 Nav2 액션 종료를 확인한 뒤 `follow_takeover` 서비스를 호출합니다.
- **추종 목표**　로봇이 차에서 **0.80 m** 떨어지도록 목표를 계산합니다. 목표 갱신에는 최소 0.5초 간격과 차량 이동량 0.20 m 기준을 사용합니다. 가까워지면 전진을 멈추고 방향을 맞출 수 있습니다. 두 거리 모두 로봇 기준점과 추정한 차량 위치 사이의 값이므로 실제 차체 간격을 확인하세요.
- **재탐색**　추종을 시작한 뒤 차를 놓치면 기존 목표를 취소하고 마지막으로 보인 방향부터 최대 3바퀴 탐색합니다. 최초 접근에서 차를 확인하지 못한 경우에는 이 탐색을 시작하지 않습니다.

### 코드 읽는 순서

| 파일 | 담당하는 일 |
|---|---|
| [rccar_v3_6.launch.py](rccar_v3_6.launch.py) | 세 프로그램 실행, 네임스페이스와 거리 설정, 종료 처리 |
| [webcam_rccar_marker_v3_6.py](webcam_rccar_marker_v3_6.py) | 웹캠 YOLO 검출, 호모그래피 변환, 확인용 지도와 마커 발행 |
| [webcam_to_pose_v3_5.py](src/rokey_pjt/rokey_pjt/webcam_to_pose_v3_5.py) | 자동 언도킹, 승인 단계 자동화, 도착 직후 재확인 |
| [webcam_to_pose.py](src/rokey_pjt/rokey_pjt/webcam_to_pose.py) | 지도 대조, 접근 후보 계산, Nav2 목표 취소와 추종 전환 |
| [추종 V3.6](following/follow_rccar_v3_6.py) · [V3.3](following/follow_rccar_v3_3.py) | 영상 지연 복구, Nav2 추종 목표 전송과 취소 |
| [V3.2](following/follow_rccar_v3_2.py) · [V3.1](following/follow_rccar_v3_1.py) · [경로 계산](following/nav2_route_v3_2.py) | 압축 깊이 복원, 검출과 좌표 변환, 탐색, 목표 후보 계산 |

<a id="calibration"></a>
## 5. 웹캠을 옮겼을 때

네 모서리가 모두 보여도 웹캠의 위치나 각도가 바뀌면 다시 보정합니다. 통합 실행을 종료하고 영상 처리 가상환경에서 실행하세요.

```bash
cd ~/rokey_ws
python3 homography_calibration.py --camera 2 --map maps/turtlebot_map2.yaml
```

기존 설치 방향에서는 다음 순서로 **A → B → C → D**를 클릭합니다. 사각형 둘레를 시계 방향으로 찍으면 대응이 틀어집니다.

```text
기존 웹캠 화면              map 기준 배치
 B ───── D                 A ───── B
 │       │                 │       │
 A ───── C                 C ───── D
```

중앙을 클릭해 지도상 약 `(1.246, -1.585) m`인지 확인합니다. 기존 보정값을 백업한 뒤 저장 창에서 **maps/turtlebot_map2_homography_2.yaml**을 지정하세요. 기본 저장 이름과 다릅니다. 보정 창을 닫고 웹캠 단독 검사부터 다시 합니다.

테이프 자체를 이동했거나 지도를 바꿨다면 기존 네 점의 지도 좌표도 다시 구해야 합니다. [보정 코드](homography_calibration.py)의 `MAP_CORNERS_M`은 기존 실습장 위치에 맞춰져 있습니다.

<a id="debug"></a>
## 6. 문제가 생겼을 때

아래 조회 명령은 별도 터미널에서 하나씩 실행합니다. 연속 조회는 Ctrl+C로 끝냅니다.

```bash
ros2 topic echo /robot3/follow_status std_msgs/msg/String --field data
ros2 topic hz /robot3/oakd/rgb/image_raw/compressed
ros2 topic hz /robot3/oakd/stereo/image_raw/compressedDepth
ros2 action list | grep /robot3
```

| 증상 | 해석과 조치 |
|---|---|
| `waiting`이 계속됨 | 도킹 중에는 정상일 수 있습니다. 언도킹 후에도 지속되면 센서, 위치 TF, 비용지도와 Nav2 액션 서버를 확인합니다. |
| 웹캠은 `LOCKED`인데 추종은 `ready` | 웹캠 위치만 고정된 상태입니다. OAK-D 시야, 깊이, 연속 검출을 확인합니다. `detected`는 전환 가능, `active`는 추종 제어가 활성화된 상태입니다. 탐색 중에도 `active`일 수 있습니다. |
| 접근 프로그램만 종료됨 | `OAK-D 추종 시작` 직후라면 정상입니다. 실제 추종은 별도 프로세스가 계속합니다. |
| `PAUSE` | 영상 지연으로 정지했습니다. 2초 내 새 영상 수신과 기존 목표 취소가 확인되면 다시 감지합니다. 시간 초과 또는 위치·라이다 이상으로 정지하면 원인을 해결한 뒤 다시 실행합니다. |
| `Failed to make progress`와 좌우 회전 반복 | 주행을 멈춥니다. RViz에서 전역 경로 `/robot3/plan`, 지역 경로 `/robot3/local_plan`, 지역 비용지도 `/robot3/local_costmap/costmap`을 비교합니다. 전역 경로가 있어도 지역 제어기가 전진 속도 0을 선택할 수 있습니다. |

### 실험 조건 공유

팀원이 비교 실험을 할 때는 출발 위치와 방향, RC카 좌표, 접근 목표, 추종 전환 여부를 함께 기록하세요. Nav2 파라미터는 각 PC의 외부 Navigation 설정에서 읽습니다. V3.6 launch가 값을 바꾸지 않습니다.

```bash
ros2 param get /robot3/global_costmap/global_costmap inflation_layer.inflation_radius
ros2 param get /robot3/local_costmap/local_costmap inflation_layer.inflation_radius
ros2 param get /robot3/controller_server FollowPath.PathAlign.scale
```

실기에서 접근 완료 후 OAK-D 추종 전환까지 확인했습니다. 구석 배치에서는 전역 0.35 m, 지역 0.20 m, PathAlign 32.0 조건에서도 우회전 직전 정체가 반복됐습니다. **PathAlign 16.0은 비교 후보**이며 동일 조건에서 개선이 검증된 기본값은 아닙니다.

## 7. 고정 더미 회피와 RViz 확인

통합 실행 시 기본값은 `dummy_avoidance:=true`입니다. 기존 RC카 전용 모드는 일반 Nav2와 `dummy_avoidance:=false`를 함께 사용합니다. **현장 시험 전용**으로 기존 1~2절의 지도·초기 자세·센서 확인과 3절의 정지 준비를 유지하세요. 기본 Nav2와 아래 Nav2를 동시에 실행하지 마세요.

제어 PC에서 기존 Nav2를 종료한 뒤 플러그인을 빌드하고 기존 설정을 복사한 새 파일에만 더미 레이어를 추가합니다. 생성기는 기존 파일을 덮어쓰지 않습니다. 기존 nav2_dummy_v3_6.yaml에 dummy_layer_v3_6::DummyLayer가 양쪽 모두 있으면 빌드 후 YAML은 그대로 사용합니다. 설정을 변경할 때는 새 출력 경로를 사용하세요.

```bash
cd ~/rokey_ws
source /opt/ros/jazzy/setup.bash
source ~/turtlebot4_ws/install/setup.bash
colcon build --packages-select dummy_layer_v3_6
source install/local_setup.bash
python3 dummy_nav2_v3_6.py "$(ros2 pkg prefix --share turtlebot4_navigation)/config/nav2.yaml" \
  "$PWD/install/nav2_dummy_v3_6.yaml" --namespace /robot3 --radius 0.18 --hold 8
```

터미널 3에서 1절 공통 설정 후 아래 명령으로 Navigation을 실행합니다.

```bash
source ~/rokey_ws/install/local_setup.bash
ros2 launch turtlebot4_navigation nav2.launch.py namespace:=/robot3 \
  params_file:="$HOME/rokey_ws/install/nav2_dummy_v3_6.yaml"
```

### 주행 없는 확인

터미널 1~3을 준비하고 **자동 출동 launch를 끈 상태**로 두 터미널에 공통 설정과 팀 가상환경을 적용해 아래 두 명령을 하나씩 동시에 실행하세요. RGB-D 정렬을 먼저 확인하세요.

```bash
python3 following/follow_rccar_v3_6.py --ros-args -r __ns:=/robot3 \
  -p stage:=detect -p aligned:=true -p dummy_avoidance:=true
python3 webcam_rccar_marker_v3_6.py --ros-args -r __ns:=/robot3 -p dummy_avoidance:=true
```

- 더미 한 개를 먼저 놓고 두 비용지도의 장애물과 RViz 원기둥이 실물에 맞는지 확인합니다. 더미만으로는 RC카 출동 마커가 생성되지 않습니다. RC카도 놓은 뒤 차를 옮겨도 최초 두 마커가 고정되어야 합니다.
- 웹캠은 보정 영역 안의 더미 박스 하단 중앙을 바닥에 투영합니다. 5회 연속, 중앙값에서 5 cm 이내일 때 `webcam_dummy`로 제안합니다. RC카와 함께 검출되면 더미의 전역 비용지도 점유값 100을 확인한 뒤 RC카 좌표를 확정합니다. 더미가 전혀 보이지 않는 경우 RC카만으로 출발할 수 있습니다.
- OAK-D는 유효한 깊이와 촬영 시각 TF를 사용합니다. 추종 노드가 가장 먼저 받은 유효 map 좌표 한 곳만 채택합니다. 양쪽에서 같은 물체를 보거나 시야에서 사라져도 바뀌지 않습니다. `/robot3/dummy_obstacle/fixed`에 10 Hz로 다시 발행하며 접근 노드가 종료돼도 유지합니다. 로봇이 멀어져 지역 지도 창 밖으로 나가면 전역에 남고 다시 가까워지면 지역에도 표시됩니다.
- 웹캠의 최초 목적지는 기존 접근 노드에 전달됩니다. OAK-D 연속 검출과 인계 확인 후 기존 Nav2 추종을 유지하며 갱신하는 경로에도 같은 더미가 반영됩니다. 접근 가능한 경로가 없으면 우회 도착을 보장할 수 없습니다.
- 고정 모드에서 R로 재측정하지 않습니다. 시험이 끝나면 두 프로그램을 모두 닫습니다. 통합 주행은 3절에 따라 정지를 확인하고 터미널 4를 종료합니다. 마지막 발행 후 기본 8초가 지나 비용지도에서 이전 점이 사라진 것을 확인하고 다음 주행을 시작합니다.
- 더미는 하나이며 이동하지 않는다는 전제입니다. 잘못 고정되면 정지 후 재시작하세요. 반경 0.18 m와 웹캠 바닥 투영 오차는 현장 검증이 필요합니다. 회피 레이어는 Nav2용이며 언도킹·직접 회전과 scan 기반 Collision Monitor에는 영상 정보가 직접 들어가지 않습니다.
