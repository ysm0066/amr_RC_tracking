# Rokey 실습장 · TurtleBot4 Gazebo 월드

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic 8.15 및 설치된 turtlebot4_ws 기준으로 작성했다. SDF와 모델 파일이 모두 들어 있어 다시 빌드할 필요가 없다. 압축을 풀었다면 run.sh가 있는 디렉터리에서 실행한다.

## Nav2와 AMCL로 주행하기

터미널 두 개를 연다. 저장소 기준 위치는 `~/rokey_ws/gazebo/rokey_lab`이다. 압축 파일은 풀고 두 터미널 모두 `run.sh`가 있는 폴더로 이동한다. 설치된 ROS 2 Jazzy, Gazebo Harmonic, turtlebot4_ws, turtlebot4_navigation, nav2_bringup, nav2_rviz_plugins 및 Gazebo Python 바인딩(gz.transport13, gz.msgs10)을 사용한다. 빅터스에서 별도 빌드 없이 실행할 수 있다.

**첫 번째 터미널**에서 아래 명령 중 하나를 실행하고 계속 켜 둔다.

```bash
bash run.sh nav
# 화면 없이 주행할 때는 위 명령을 종료한 뒤 bash run.sh nav-headless
```

기본적으로 도킹 상태에서 기다린다. 기본 카메라는 근접 시점이며 `LAB_VIEW=course bash run.sh nav`로 변경할 수 있다. RViz 왼쪽의 Navigation과 Localization이 모두 active가 될 때까지 기다린다. 전역 경로는 파랑, 지역 경로는 초록, 라이다는 주황이다.

**두 번째 터미널**에서 A 구역 접근 시험을 시작한다.

```bash
bash run.sh drive
```

- 가상 로봇이 도킹 중이면 Create 3의 `/robot3/undock`을 실행한 뒤 `/robot3/navigate_to_pose`에 목표 (1.641, −1.263, −123.2°)를 보낸다. 이 좌표는 실기 접근 기록에서 골랐다. 테이프 중심과 다르다.
- 결과가 PASS이면 정지까지 확인한 것이다. 그 뒤 같은 두 번째 터미널에서 아래 명령을 순서대로 한 번씩 실행할 수 있다. 좌표는 map 기준 m, m, 도 단위다. CSV는 선택 사항이며 절대 경로를 권장한다. 상대 경로는 run.sh 폴더 기준이다.

```bash
bash run.sh drive --goal 1.50 1.50 90 --csv /tmp/rokey_C.csv
bash run.sh drive --cancel --goal 1.55 3.40 90
```

- 취소 시험은 주행 시작 1초가 지난 뒤 전진 속도 절댓값이 0.04 m/s를 넘으면 취소하고 CANCELED 응답과 정지를 확인한다. 실제 도착을 검사하지 않는다.
- 직접 목표를 고르려면 새로 실행한 상태에서 `bash run.sh drive --undock-only` 후 RViz의 **Nav2 Goal**을 사용한다. 지도 흰색 영역에서 클릭하고 방향을 드래그한다. 다른 목표가 진행 중일 때 명령을 겹쳐 보내지 않는다. 첫 터미널에서 Ctrl+C로 전체 시험을 종료한다.
- `drive`는 가상 월드의 위치, /clock, 스캔, 오도메트리, TF, AMCL 및 주행 노드의 활성 상태를 확인한다. Gazebo 위치는 시작 전 점검과 결과 측정에만 사용한다. AMCL이 `map → odom`을 발행한다. `rviz` 비교 모드나 다른 Nav2를 동시에 실행하지 않는다.
- `amcl_sim.yaml`에 초기 자세와 이동 갱신 간격을 지정했다. `nav2_sim.yaml`은 설치된 TurtleBot4 설정의 사본이며 전역·지역 감쇠 3/7, PathAlign 32, 최고 속도 0.26 m/s를 유지했다. 제어기 위치 허용 범위는 0.055 m, 각도는 0.12 rad, 계획기 허용 범위는 0.08 m다. 실제 하드웨어 설정은 바꾸지 않는다.
- PASS는 Nav2 성공과 전역 경로 수신, Gazebo 기준 0.16 m 및 15° 이내, 정지 확인, 관측된 범퍼·낭떠러지·스톨·바퀴 들림 경보 없음으로 판정한다. 제어기의 도착 판단은 추정 좌표에 기반한다. 정지는 결과 수신 후 1.5초 이상 기다리고 최근 0.9초 표본에서 선속도 0.01 m/s, 각속도 0.025 rad/s 미만 및 위치 변화 1cm 미만으로 검사한다.
- 가상 모델에서 도킹 전후에 실물 센서 전원 서비스 `start_motor`, `stop_motor`, `oakd/*_camera`가 없다는 로그와 정차 중 속도 명령 만료 경고가 나올 수 있다. 시험에서는 /robot3/scan 수신과 이동을 별도로 확인했다. 지도 밖이나 라이다보다 낮은 상자 위로 목표를 지정하지 않는다. 이 시험에는 RC카 추종이나 자동 복귀가 포함되지 않는다.

## 지도와 라이다만 비교하기

```bash
bash run.sh rviz
```

Gazebo와 TurtleBot4 Standard 한 대, 도크, RViz를 연다. RViz는 잠시 후 열리며 원본 지도의 복사본과 가상 라이다를 겹쳐 표시한다. 로봇은 (0.03, −0.03) m에서 −X 방향으로 도킹된 상태로 시작한다. 이 자세는 시뮬레이션용으로 선택했다. Gazebo 창을 닫거나 터미널에서 Ctrl+C로 종료한다. RViz의 설정 저장 질문은 변경 사항이 있을 때만 저장한다.

| 명령 | 실행 내용 |
|---|---|
| `bash run.sh` | Gazebo와 /robot3, 도크, 시계와 외부 웹캠 브리지 |
| `bash run.sh world` | 로봇 없이 Gazebo 월드만 보기 |
| `bash run.sh server` | GUI 없이 단독 Gazebo 서버 실행 |
| `bash run.sh headless` | GUI 없이 로봇과 ROS 브리지 실행 |
| `LAB_VIEW=close bash run.sh world` | 중앙 기둥과 주황색 구역 가까이 보기 |
| `LAB_VIEW=map bash run.sh world` | 위에서 내려다보기 |

모드는 한 번에 하나씩 실행한다. 월드 단독 실행에는 Gazebo와 Jazzy 환경이 필요하다. 로봇 모드에는 turtlebot4_gz_bringup 및 Create 3, ROS Gazebo 연동 패키지가 필요하다. rviz 모드에는 RViz2, nav2_map_server, nav2_lifecycle_manager도 필요하다. 별도 워크스페이스라면 해당 설치 환경을 먼저 source한다. NVIDIA 강제 선택을 생략하려면 LAB_CPU=1을 설정한다.

## 좌표와 주제

- 지도는 maps/turtlebot_map2.yaml 및 PGM 원본 사본이다. 가로 117칸, 세로 323칸, 한 칸 0.05 m, 원점 (−0.288, −4.897) m, 회전 0 rad이다. Gazebo의 XY를 ROS map의 XY로 사용한다. PGM 맨 위가 +Y 방향이다.
- 기본 통신은 ROS_DOMAIN_ID=87, Fast DDS의 로컬 루프백과 공유 메모리(loopback.xml), GZ_IP=127.0.0.1, GZ_PARTITION=rokey_lab_$USER다. LAB_DOMAIN과 LAB_PARTITION으로 변경할 수 있다. 실물 로봇 도메인과 별도로 유지한다. env.sh는 이 터미널에만 통신 설정을 적용한다.
- rviz 모드에서는 /robot3/map과 초기 자세 기준 고정 map → odom 변환을 제공한다. 위치추정이나 Nav2를 자동 실행하지 않는다. 누적 오도메트리 오차를 보정하지 않으므로 AMCL은 nav 또는 nav-headless 모드에서 실행한다.
- 로봇 모드의 주요 토픽은 /robot3/scan, /robot3/odom, /robot3/oakd/rgb/preview/image_raw, /clock, /rokey/webcam/image다. 가상 외부 카메라는 640 × 480, 12 Hz 설정이며 실제 USB 카메라 장치 번호를 사용하지 않는다.
- 별도 터미널에서 토픽을 확인할 때는 같은 환경을 사용한다.

```bash
source ./env.sh
ros2 topic echo /robot3/scan --once --field angle_min
```

## 월드 구성과 조정

- rokey_lab.sdf는 독립 실행용이다. 로봇과 도크를 띄우는 lab.launch.py는 rokey_lab_tb4.sdf를 읽는다. 이 파일은 현재 Create 3 모델이 직접 로드하는 Sensors와 Contact 플러그인을 제외했다. 두 파일의 벽 좌표는 동일하다. SDF만 복사하면 메시를 찾을 수 없으므로 assets 디렉터리도 함께 둔다.
- build_world.py의 CHAINS는 m 단위 벽 중심선이다. 지도에 명확히 보이는 경계를 우선으로 모델링했고, _photo가 포함된 구간은 사진을 참고해 보완했다. 사물함 쪽 등 관측되지 않은 부분의 치수와 실제 통로 폭은 현장 확인이 필요하다. 지도에 있던 고립된 점들은 영구 벽으로 만들지 않았다.
- HEIGHT=0.30 m, THICKNESS=0.009 m, 바닥 타일 한 변 0.60 m를 가정했다. 기둥·벽은 박스 충돌체다. 테이프와 횡단부는 평지 위 시각 표시다. 작은 받침, 삼각대, 책상, 공유기 등은 시각 모델로만 두었다. 검은 상자 세 개와 흰 수납함은 별도 충돌체이고 주행 구역에서 필요에 따라 제거할 수 있다. 다른 실습 로봇이나 이동 RC카는 고정 장애물로 넣지 않았다.
- A 구역 중심은 (1.246, −1.585) m이고 변 길이는 0.60 m이다. ZONES의 다른 구역 위치와 크기, 상자 위치는 사진과 영상에 따른 추정이다. CAMERA는 웹캠 2의 네 보정점에 맞춘 핀홀 모델이며 실제 설치 높이와 렌즈 왜곡까지 측정한 값은 아니다.
- 원본 지도를 수정하지 않고 파라미터를 변경해 다시 생성하려면 NumPy, Pillow, PyYAML이 있는 환경에서 아래 명령을 실행한다. 재생성 시 이 폴더의 SDF 두 개와 assets 안의 생성 모델을 갱신한다.

```bash
python3 build_world.py
gz sdf -k rokey_lab.sdf
gz sdf -k rokey_lab_tb4.sdf
python3 check.py
```

check.py는 두 SDF의 충돌 벽 일치 여부와 지도 점유 셀 중심에서 가장 가까운 충돌 벽의 평면 거리 분포를 검사한다. 지도에 관측되지 않은 추가 구조물, 실측 높이, 주행 성공률은 검사 범위에 포함되지 않는다.
