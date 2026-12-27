# TurtleBot4 RC카 추종 실습 가이드 · 웹캠 V2 + 추종 V3.4

고정 웹캠이 RC카의 최초 위치를 찾으면 TurtleBot4가 그쪽으로 접근합니다. 로봇의 OAK-D가 차를 확인하면 기존 접근을 종료하고 움직이는 차를 따라갑니다. 두 단계 모두 외부에서 실행한 Nav2가 경로를 계산하고 주행합니다.

**처음 실행하는 팀원은 1~4절을 순서대로 진행하세요.** [기존 README](README.md)의 V3 예제와 실행 방법이 다릅니다. 특히 V3.4는 Nav2가 필요합니다. 이 문서는 `/robot3`, ROS 2 Jazzy, `~/rokey_ws` 기준입니다.

> **현재 검증 범위** · 단독 추종 시험에서는 영상 지연 5회 모두 자동 회복 후 목표를 다시 보냈습니다. 통합 시험에서 중앙 접근은 Nav2가 성공을 보고했지만 0.30 m까지의 추가 직진은 중단됐습니다. 구석 배치에서는 경로를 따라가지 못한 사례가 있습니다. 실기에서 웹캠 접근부터 OAK-D 추종 전환까지 전 과정을 성공한 기록은 아직 없습니다.

## 1. 무엇이 어떤 역할을 하나요?

| 순서 | 파일 | 입력과 결과 |
|---|---|---|
| ① 위치 보정 | [호모그래피 도구](homography_calibration.py) | 바닥의 60 × 60 cm 사각형과 지도상의 네 점을 대응시켜 웹캠 픽셀을 지도 좌표(m)로 변환합니다. |
| ② 위치 고정 | [웹캠 V2](webcam_rccar_marker_v2.py) | 영역 안에 RC카 한 대가 5프레임 연속 검출되고 각 좌표가 중앙값에서 5 cm 이내면 바운딩 박스 중심의 지도 좌표를 고정합니다. |
| ③ 최초 접근 | [webcam_to_pose](src/rokey_pjt/rokey_pjt/webcam_to_pose.py) | 지도 일치를 검사하고 차에서 0.30 m 떨어진 접근 후보를 골라 Nav2에 보냅니다. |
| ④ 추종 전환 | [추종 V3.4](following/follow_rccar_v3_4.py) | OAK-D 연속 감지와 거리·TF를 확인합니다. 접근 중이면 기존 액션 종료를 확인한 뒤 `follow_takeover`로 제어를 넘깁니다. |
| ⑤ 이동 표적 추종 | [Nav2 목표 갱신](following/follow_rccar_v3_3.py) | OAK-D로 추정한 차 위치에서 0.80 m 떨어진 목표를 보냅니다. 마지막 목표 전송 후 0.5초 이상 지나고 차가 0.20 m 이상 이동하면 갱신합니다. |

**0.30 m와 0.80 m는 서로 다른 노드의 설정입니다.** 둘 다 로봇 중심 기준 목표 거리이며 차체 사이의 실제 간격은 다릅니다. 주행 속도는 Nav2 설정을 따릅니다. 탐색과 방향 정렬은 추종 노드가 직접 제어합니다.

## 2. 처음 한 번 준비하기

팀의 TurtleBot4 및 Nav2 환경이 구성된 Ubuntu 24.04 PC를 기준으로 합니다. 새 PC라면 [기존 README의 환경 준비](README.md#1-처음-준비할-것)를 참고하고 TurtleBot4 Navigation, Viz, Nav2 Simple Commander도 준비하세요. 로봇과 PC의 ROS 도메인, DDS 설정 및 시각을 맞춥니다. 실습 PC의 `ROS_DOMAIN_ID`는 3입니다.

**가중치 두 개는 팀에서 별도로 받아 아래 위치에 둡니다.** 저장소의 `.gitignore`가 새 `*.pt` 파일을 제외합니다. 모델 클래스 이름은 대소문자를 포함해 `RCcar`입니다.

| 용도 | 저장소 기준 경로 | 영상 |
|---|---|---|
| 고정 웹캠 | `yolo26s_default_best.pt` | 2번 웹캠, 640 × 480 |
| TurtleBot4 OAK-D | `etc/yolo26n_v3_best.pt` | 704 × 704 압축 RGB 및 16UC1 압축 Depth |

`following/`은 폴더 전체가 필요합니다. V3.4가 V3.1~V3.3과 `nav2_route_v3_2.py`를 불러옵니다. 지도는 [turtlebot_map2.yaml](maps/turtlebot_map2.yaml)과 [PGM](maps/turtlebot_map2.pgm), 웹캠은 [두 번째 보정 파일](maps/turtlebot_map2_homography_2.yaml)을 사용합니다.

새로 받았거나 ROS 패키지를 수정했다면 빌드합니다. 아래 경로는 실습 PC 기준입니다. 다른 곳에 TurtleBot4 패키지를 설치했다면 그 환경을 불러오세요.

```bash
cd ~/rokey_ws
source /opt/ros/jazzy/setup.bash
source ~/turtlebot4_ws/install/setup.bash
ros2 pkg prefix turtlebot4_navigation
ros2 pkg prefix turtlebot4_viz
ros2 pkg prefix nav2_simple_commander
colcon build --base-paths src --packages-select rokey_pjt --symlink-install
source install/setup.bash
ros2 pkg executables rokey_pjt | grep webcam_to_pose
ls -lh yolo26s_default_best.pt etc/yolo26n_v3_best.pt
```

## 3. 터미널 공통 설정과 사전 확인

**새 터미널을 열 때마다** 아래 설정을 적용합니다. 이미 설정된 환경에서는 중복 실행할 필요가 없습니다.

```bash
cd ~/rokey_ws
source /opt/ros/jazzy/setup.bash
source ~/turtlebot4_ws/install/setup.bash
source install/setup.bash
export ROBOT_NS=/robot3
```

Python 영상 프로그램을 실행할 터미널에서는 팀의 가상환경도 활성화합니다. 이 PC에서는 `source ~/venvs/rokey_venv/bin/activate`, README대로 만든 환경에서는 `source .venv/bin/activate`를 사용합니다.

처음에는 주행 없이 OAK-D 영상과 거리부터 확인합니다.

```bash
python3 following/follow_rccar_v3_4.py --ros-args -r __ns:="$ROBOT_NS" -p stage:=detect
```

RC카를 움직여 RGB 박스와 깊이 측정 영역이 같은 대상을 가리키는지 살펴보고 거리 표시를 확인합니다. 확인 후 **Q로 닫습니다.** `aligned:=true`는 정렬을 확인했다는 표시입니다. 픽셀 정렬을 자동으로 교정하지 않습니다.

> **주행 전 준비** · 기존 추종 노드, 키보드 조종 및 다른 주행 목표를 종료하세요. 주행 공간을 비우고 로봇의 물리적 정지 수단을 확인하세요. 통신이 끊기면 아래 소프트웨어 정지 명령이 도달하지 않을 수 있습니다. 터미널 7에 명령을 준비해 두고 멈춰야 할 때만 실행합니다.

```bash
ros2 topic pub --once --keep-alive 3 "$ROBOT_NS/follow_event" std_msgs/msg/String "{data: stop}"
```

정지 후 실제 로봇과 Nav2 목표 종료를 확인하세요. 통합 모드에서 `stop`을 보낸 뒤 다시 실험하려면 터미널 5와 6의 프로그램을 종료하고 순서대로 다시 실행합니다.

## 4. 통합 실행 순서

### 터미널 1 · Localization

```bash
ros2 launch turtlebot4_navigation localization.launch.py \
  namespace:="$ROBOT_NS" map:="$HOME/rokey_ws/maps/turtlebot_map2.yaml"
```

### 터미널 2 · RViz

```bash
ros2 launch turtlebot4_viz view_navigation.launch.py namespace:="$ROBOT_NS"
```

Fixed Frame을 `map`으로 두고 **2D Pose Estimate**로 현재 위치와 차체 방향을 지정합니다. 레이저 점과 지도 벽이 맞는지 확인하세요. 웹캠 표시를 보려면 **Add → MarkerArray**에서 `/robot3/webcam_markers`를 선택합니다.

### 터미널 3 · Navigation

```bash
ros2 launch turtlebot4_navigation nav2.launch.py namespace:="$ROBOT_NS"
```

### 터미널 4 · 외부 웹캠

보정 창을 닫고 RC카를 테이프 안에 놓습니다. Python 가상환경을 활성화한 상태에서 실행합니다.

```bash
python3 webcam_rccar_marker_v2.py --ros-args -r __ns:="$ROBOT_NS"
```

`LOCKED`와 빨간 점이 나오면 RViz의 위치도 확인합니다. 좌표가 고정되면 웹캠 YOLO 추론이 중단되어 박스가 사라집니다. 웹캠 창은 계속 열어 두세요. **R**은 출발 전 재측정, **Q**는 웹캠 종료입니다. 주행 중에는 재측정하지 마세요.

### 터미널 5 · OAK-D 추종 대기

Python 가상환경을 활성화하고 실행합니다.

```bash
python3 following/follow_rccar_v3_4.py --ros-args \
  -r __ns:="$ROBOT_NS" -p stage:=handoff -p aligned:=true \
  -p standoff:=0.8 -p search_turns:=3
```

`handoff / ready`는 대기 상태입니다. **통합에서는 수동 start를 보내지 않습니다.** 도킹 중에는 언도킹과 센서 확인이 끝날 때까지 `waiting`일 수 있습니다.

### 터미널 6 · 접근과 자동 전환

```bash
ros2 run rokey_pjt webcam_to_pose --ros-args \
  -r __ns:="$ROBOT_NS" -p auto_follow:=true -p standoff:=0.3
```

1. 도킹 중이면 주변을 확인하고 안내가 나올 때 `u`와 Enter로 언도킹합니다.
2. 접근 목표 및 로봇 위치를 확인하고 안내가 나오면 `g`와 Enter로 주행을 승인합니다.
3. 출발 전부터 OAK-D가 차를 확인하면 바로 추종으로 넘어갈 수 있습니다. 이동 중 감지되면 기존 목표를 취소하고 종료 결과를 확인합니다.
4. `OAK-D 추종 시작`과 `active`를 확인한 후 RC카를 움직여 추종을 확인합니다. 접근 프로그램이 정상적으로 종료돼도 터미널 5의 추종은 계속될 수 있습니다.

**판정 기준** · 웹캠의 `LOCKED`는 외부 카메라의 위치 고정만 뜻합니다. OAK-D에서 검출과 거리·TF가 3회 연속 유효해야 `detected`가 됩니다. 접근 종료까지 전환되지 않으면 자동 탐색을 시작하지 않습니다.

## 5. 상태 확인과 문제 해결

공통 설정을 적용한 추가 터미널에서 아래 명령을 한 번에 하나씩 실행합니다. `Ctrl+C`로 해당 조회를 끝냅니다.

```bash
ros2 topic echo "$ROBOT_NS/follow_status" std_msgs/msg/String --field data
ros2 topic hz "$ROBOT_NS/oakd/rgb/image_raw/compressed"
ros2 topic hz "$ROBOT_NS/oakd/stereo/image_raw/compressedDepth"
ros2 action list | grep "$ROBOT_NS"
```

| 증상 | 확인 방법 |
|---|---|
| `waiting`이 지속됨 | 도킹 상태, 영상과 scan, map → base_link TF, 전역 비용지도, navigate_to_pose 서버를 확인합니다. |
| `ready`에서 전환되지 않음 | OAK-D 화면에서 차가 실제로 보이는지, 거리와 검출이 연속으로 표시되는지 확인합니다. 웹캠 좌표만으로 추종을 시작하지 않습니다. |
| `PAUSE` | 탐색·추종 중 처리 영상이 0.4초보다 오래되면 정지합니다. 2초 안에 새 영상과 기존 주행 취소를 확인하면 다시 감지합니다. 2초 초과, 라이다·위치 이상 또는 수동 정지는 자동 재개 대상에서 제외합니다. |
| `직진 구간의 지도 여유 공간이 부족합니다` | Nav2 도착 후 0.30 m까지 추가 직진하는 구간이 지도 검사에서 거부됐습니다. 실제 정지 거리를 확인하고 검사 조건은 유지합니다. |
| `Failed to make progress` 반복 | 정지 후 RViz에서 `/robot3/plan`, `/robot3/local_plan`, 로봇 방향과 비용지도를 함께 봅니다. 구석 배치에서 칸막이 우회 경로가 생성됐지만 진전이 부족했습니다. 원인은 미확정입니다. |

### 고정 웹캠을 옮겼을 때

위치나 각도가 바뀌면 네 모서리가 보여도 다시 보정합니다. 이 절차는 기존 지도와 바닥 사각형 위치를 유지한 경우에 적용됩니다. 웹캠 프로그램을 먼저 닫습니다.

```bash
python3 homography_calibration.py --camera 2 --map "$HOME/rokey_ws/maps/turtlebot_map2.yaml"
```

현재 설치 방향에서 A 왼쪽 아래 → B 왼쪽 위 → C 오른쪽 아래 → D 오른쪽 위를 클릭합니다. 중앙 예상값은 약 `(1.246, -1.585) m`입니다. **YAML 저장**의 기본 파일명은 이전 버전용입니다. 새 이름으로 저장하고 기존 보정본을 보존하세요. V2가 읽는 경로는 `maps/turtlebot_map2_homography_2.yaml`로 고정돼 있으므로 새 파일을 적용할 때는 별도 버전의 웹캠 코드에서 `CALIBRATION`을 새 경로로 지정합니다.

### 웹캠 없이 V3.4만 시험할 때

터미널 1~3을 유지하고 4~6 프로그램은 종료합니다. Python 가상환경에서 아래 명령으로 추종을 대기시킵니다.

```bash
python3 following/follow_rccar_v3_4.py --ros-args \
  -r __ns:="$ROBOT_NS" -p stage:=follow -p aligned:=true \
  -p standoff:=0.8 -p search_turns:=3
```

**단독 시험에서만** 별도 터미널에서 아래 명령을 보냅니다. 도킹 중이면 언도킹하고 탐색을 시작합니다. 정지는 3절의 `stop`을 사용합니다.

```bash
ros2 topic pub --once --keep-alive 3 "$ROBOT_NS/follow_event" std_msgs/msg/String "{data: start}"
```
