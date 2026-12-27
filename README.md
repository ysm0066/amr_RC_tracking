# AMR RC Tracking

TurtleBot4가 OAK-D 카메라로 RC카를 찾아 일정 거리를 유지하며 따라가는 ROS 2 프로젝트입니다. 처음 실행할 때는 [탐지 확인](#3-탐지-확인)까지 진행하세요. 이 단계에서는 로봇이 움직이지 않습니다.

주 실행 파일은 [etc/follow_rccar_v3.py](etc/follow_rccar_v3.py)입니다. YOLO로 `RCcar`를 찾고, 깊이 영상과 카메라 내부 파라미터로 위치를 계산합니다. TF로 목표 위치를 `odom`에 기록하고 `base_link` 기준 거리와 방향을 구해 전방 라이다 정보와 함께 속도를 결정합니다. 이 경로는 Nav2나 외부 웹캠 없이 `cmd_vel`에 직접 속도를 발행합니다.

## 1. 처음 준비할 것

- 개발 환경은 Ubuntu 24.04, ROS 2 Jazzy, Python 3입니다. 로봇과 PC의 ROS 통신 설정을 맞추고 TurtleBot4에서 OAK-D와 라이다를 켜세요.
- **팀에서 사용하는 가중치 `yolo26n_v3_best.pt`를 별도로 받아 `etc/`에 넣으세요.** Git에는 가중치, 촬영 원본, 학습용 이미지와 라벨이 없습니다. 기존 모델로 추종할 때는 학습 데이터가 필요 없습니다.
- 아래 예시는 작업공간을 `~/rokey_ws`, 로봇 네임스페이스를 `/robot3`로 가정합니다. 로봇 번호는 실제 기기에 맞추세요.

처음 받는 팀원만 다음 명령을 실행합니다. 이미 작업공간이 있다면 복제 단계를 건너뜁니다.

```bash
git clone https://github.com/ysm0066/amr_RC_tracking.git ~/rokey_ws
```

ROS 2 Jazzy가 설치된 PC에서 필요한 패키지를 준비합니다. 기존 팀 환경에 의존성이 있다면 해당 환경을 그대로 사용하세요.

```bash
cd ~/rokey_ws
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-venv python3-opencv python3-tk python3-pil.imagetk python3-yaml \
  ros-jazzy-cv-bridge ros-jazzy-message-filters ros-jazzy-tf2-ros \
  ros-jazzy-tf2-geometry-msgs ros-jazzy-irobot-create-msgs
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python3 -m pip install 'ultralytics==8.4.253' 'numpy<2'
colcon build --base-paths src --symlink-install
```

`colcon`은 `src/`의 실습 패키지 3개를 빌드합니다. 추종 스크립트는 Python으로 직접 실행합니다.

## 2. 터미널과 로봇 연결 확인

**터미널 A와 B 각각** 아래 환경을 적용합니다. A는 추종 노드용, B는 상태 확인과 시작·정지 명령용입니다. 별도 가상환경을 사용한다면 활성화 경로를 바꾸세요.

```bash
cd ~/rokey_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source .venv/bin/activate
export ROBOT_NS=/robot3
```

터미널 B에서 로봇의 토픽과 액션을 확인합니다.

```bash
ros2 topic list | grep "^$ROBOT_NS/"
ros2 action list | grep "^$ROBOT_NS/undock"
```

| 네임스페이스 아래 이름 | 확인할 내용 |
| --- | --- |
| `oakd/rgb/image_raw/compressed`, `oakd/stereo/image_raw` | RGB와 깊이 영상이 함께 들어오는지 확인 |
| `oakd/rgb/camera_info` | RGB 영상과 해상도 및 프레임이 일치하는지 확인 |
| `scan`, `dock_status` | 전방 거리와 도킹 상태가 계속 갱신되는지 확인 |
| `tf`, `tf_static` | 카메라, `base_link`, `odom` 사이의 변환 확인 |
| `undock` | 도킹 상태에서 출발할 때 필요한 액션 서버 |

## 3. 탐지 확인

터미널 A에서 실행합니다.

```bash
python3 etc/follow_rccar_v3.py --ros-args -r __ns:="$ROBOT_NS" -p stage:=detect
```

1. 화면에서 RC카에 탐지 상자가 표시되는지 확인합니다.
2. RC카를 좌우로 옮겨 RGB와 깊이 영상에서 같은 위치에 있는지 확인합니다. 가까이 가져가면 표시 거리가 줄어드는지도 확인합니다.
3. 화면에서 Q 또는 Esc를 누르거나 터미널에서 Ctrl+C로 종료합니다.

RGB와 깊이 메시지는 최대 0.1초 차이로 짝을 맞춥니다. **시간이 맞아도 두 영상의 픽셀 위치는 어긋날 수 있습니다.** 위치가 다르면 카메라 설정을 먼저 점검하세요. `aligned:=true`는 사용자가 정렬을 확인했다는 표시이며 영상을 보정하지 않습니다.

화면이 없는 PC에서는 실행 인자에 `-p show:=false`를 추가하고 다른 PC에서 `$ROBOT_NS/follow_detection/compressed` 영상을 확인하세요. 모델을 다른 위치에 뒀다면 `-p model_path:="$HOME/models/yolo26n_v3_best.pt"`처럼 지정합니다.

## 4. 회전과 추종 시험

> **실제 로봇이 움직입니다.** Nav2와 다른 속도 제어기를 중지하고 주변 공간을 확보하세요. 두 단계 모두 시작 시 도킹 중이면 먼저 언도킹합니다. 라이다보다 낮은 장애물은 보이지 않을 수 있습니다. 비상 정지 수단을 준비하세요.

터미널 B에서 아래 **정지 명령**을 바로 사용할 수 있도록 준비합니다.

```bash
ros2 topic pub --once --keep-alive 3 "$ROBOT_NS/follow_event" std_msgs/msg/String "{data: stop}"
```

### 회전 시험

터미널 A에서 실행합니다. 아래 시작 명령을 보내면 언도킹 후 전진 없이 회전하며 RC카를 찾습니다. RC카 방향을 향하는지 확인하고 정지 명령을 보낸 뒤 A에서 Ctrl+C로 종료합니다.

```bash
python3 etc/follow_rccar_v3.py --ros-args -r __ns:="$ROBOT_NS" -p stage:=turn
```

### 시작 명령

회전 또는 추종 노드에 `follow_event start 대기`가 표시되고 센서 수신을 확인한 뒤 터미널 B에서 한 번 실행합니다. 대상을 놓치면 로봇이 다시 회전하며 탐색할 수 있습니다.

```bash
ros2 topic pub --once --keep-alive 3 "$ROBOT_NS/follow_event" std_msgs/msg/String "{data: start}"
```

### 저속 추종 시험

회전 시험을 마치고 영상 정렬을 확인한 뒤 터미널 A에서 실행합니다. 첫 시험은 최대 속도 0.1 m/s, 유지 거리 1.0 m로 설정합니다. 터미널 B에서 위 시작 명령을 다시 보내고, 시험이 끝나면 정지 명령을 보낸 뒤 실제 정지를 확인하고 노드를 종료합니다.

```bash
python3 etc/follow_rccar_v3.py --ros-args -r __ns:="$ROBOT_NS" \
  -p stage:=follow -p aligned:=true -p max_speed:=0.1 -p standoff:=1.0
```

## 5. 설정과 문제 해결

| 실행 중 변경 가능한 파라미터 | 코드 기본값 | 허용 범위 |
| --- | ---: | --- |
| `max_speed` 최대 전진 속도 | 0.3 m/s | 0 초과, 0.3 이하 |
| `standoff` 유지 거리 | 0.8 m | 0.6 이상, 4.0 이하 |
| `max_turn_speed` 추종 회전 속도 상한 | 0.4 rad/s | 0 초과, 1.0 이하 |
| `search_turn_speed` 탐색 회전 속도 | 0.25 rad/s | 0 초과, 0.5 이하 |

터미널 B에서 다음과 같이 변경합니다. 재시작하면 실행 인자 또는 기본값이 적용됩니다.

```bash
ros2 param set "$ROBOT_NS/follow_rccar_v3" standoff 1.2
```

| 증상 | 먼저 확인할 내용 |
| --- | --- |
| 모델 파일 또는 클래스 오류 | 가중치 경로와 모델 클래스 이름 `RCcar`의 대소문자를 확인합니다. |
| 화면이 `Waiting for RGB + depth + camera_info`에서 멈춤 | 네임스페이스와 ROS_DOMAIN_ID를 확인합니다. 깊이는 `16UC1`(mm) 또는 `32FC1`(m)이어야 합니다. |
| 시작 명령이 무시됨 | `detect`에서는 이동 명령을 무시합니다. 다른 단계에서는 도킹 상태, 영상, 전방 scan 수신을 확인한 뒤 다시 시작합니다. |
| 회전만 하고 전진하지 않음 | `stage`가 `follow`인지, 목표가 유지 거리 밖에 있는지, 전방 여유 공간과 깊이값이 유효한지 확인합니다. TF 변환이 불가능해도 전진이 제한됩니다. |

## 6. 웹캠 좌표로 접근하다가 OAK-D 추종으로 전환

각 터미널에서 2절의 환경을 적용합니다. `turtlebot_map2.yaml`로 기존 Localization, RViz, Navigation을 실행하고 RViz에서 초기 위치를 확인합니다. 다른 추종 노드나 수동 속도 제어기는 동시에 실행하지 않습니다.

고정 웹캠 터미널에서 `yolo26s_default_best.pt`와 저장된 보정값으로 RC카 위치를 고정합니다. 화면에 `LOCKED`가 표시되는지 확인합니다.

```bash
python3 webcam_rccar_marker.py --ros-args -r __ns:="$ROBOT_NS"
```

OAK-D 터미널에서 RGB와 깊이 영상의 정렬을 확인한 후 다음 명령으로 감지를 시작합니다. 이 단계에서는 속도 명령을 보내지 않습니다. `follow_event start`는 사용하지 않습니다.

```bash
python3 etc/follow_rccar_v3.py --ros-args -r __ns:="$ROBOT_NS" \
  -p stage:=handoff -p aligned:=true
```

주행 터미널에서 다음 명령을 실행합니다. 도킹 상태라면 주변을 확인하고 U와 Enter로 언도킹합니다. G와 Enter로 접근 및 자동 전환을 승인합니다.

```bash
ros2 run rokey_pjt webcam_to_pose --ros-args -r __ns:="$ROBOT_NS" -p auto_follow:=true
```

- OAK-D가 3회 연속 RC카를 감지하고 깊이와 TF가 유효하면 현재 접근 또는 직진 보정 액션을 취소합니다. 액션 종료 후 추종 노드가 감지를 재확인하고 추종을 시작합니다. G 입력 시 이미 감지가 확인되면 바로 추종합니다.
- 끝까지 감지하지 못하면 고정 좌표에서 0.30 m 떨어진 지점을 목표로 접근하고 종료합니다. 이는 로봇 중심 기준이며 실제 차체 간격은 더 작습니다. 전환 후에는 추종 노드의 유지 거리 0.80 m를 적용하며 후진하지 않습니다.
- 전환 도중 감지가 사라지면 정지합니다. 추종 시작 후 놓친 경우에는 기존 회전 탐색을 사용합니다. 이전 Nav2 목표를 자동으로 재개하지 않습니다.
- 추종 전환 후에는 주행 터미널이 종료됩니다. OAK-D 창에서 Q를 누르거나 아래 명령으로 정지합니다. 정지 후 다시 시작하려면 OAK-D와 주행 노드를 재실행합니다.

```bash
ros2 topic pub --once --keep-alive 3 "$ROBOT_NS/follow_event" std_msgs/msg/String "{data: stop}"
```

## 7. 저장소 안내

| 경로 | 용도 |
| --- | --- |
| [etc/](etc/) | V3 추종 스크립트, 이전 추종 예제, 카메라 촬영 및 정렬 도구 |
| [src/rokey_pjt/](src/rokey_pjt/) | 깊이 확인과 Nav2 주행 실습 |
| [src/pub_sub_example/](src/pub_sub_example/), [src/turtlebot4_beep/](src/turtlebot4_beep/) | ROS 2 발행·구독 및 로봇 소리 제어 실습 |
| [yolo_training/](yolo_training/) | 데이터 준비 코드, 버전별 학습 노트북과 결과 보고서 |
| [maps/](maps/), [homography_calibration.py](homography_calibration.py) | SLAM 지도와 고정 웹캠의 바닥 좌표 보정 도구 |

고정 웹캠 보정은 별도 작업입니다. Tkinter가 설치된 GUI 환경에서 아래 명령을 실행하고 카메라 번호를 실제 장치에 맞추세요. 기본 지도는 `maps/turtlebot_map2.yaml`입니다. 대응점을 직접 지정하려면 `--manual`을 추가합니다. 이 도구는 주행 명령을 보내지 않습니다.

```bash
python3 homography_calibration.py --camera 2
```
