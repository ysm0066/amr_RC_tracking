"""웹캠 V2 → 고정점 접근 → OAK-D V3.4 추종을 한 터미널에서 실행한다.

cd ~/rokey_ws
source ~/venvs/rokey_venv/bin/activate
source install/setup.bash
ros2 launch ./rccar_v3_4.launch.py
이미 Localization, RViz, Navigation이 실행 중이면 bringup:=false 를 추가한다.

RViz에서 초기 위치 확인 → 웹캠 LOCKED → 이 터미널에서 a + Enter.
이후 안내에 따라 도킹 중이면 u + Enter, 주행 승인 시 g + Enter.
handoff 모드이므로 start를 따로 발행하지 않는다. 전체 종료는 Ctrl+C.
"""
import os
from pathlib import Path
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction, Shutdown)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

ROOT = Path(__file__).resolve().parent

# ROS launch의 자식 프로세스는 표준 입력을 직접 받지 못한다.
# 접근 프로세스만 제어 터미널에 연결한다. 셸 문자열에 ROS 인자를 삽입하지 않는다.
APPROACH_GATE = r'''
set -e
exec </dev/tty >/dev/tty 2>&1
echo
echo "[준비] RViz 초기 위치와 웹캠 LOCKED 확인 후 이 터미널에 a + Enter"
while IFS= read -r key; do
    case "$key" in
        a|A) exec "$@" ;;
        *) echo "접근 대기 중입니다. a + Enter로 준비 확인, Ctrl+C로 전체 종료" ;;
    esac
done
exit 1
'''


def include(package, filename, namespace, **kwargs):
    # 각 launch의 params_file과 namespace가 다른 launch에 섞이지 않도록 분리한다.
    path = Path(get_package_share_directory(package)) / 'launch' / filename
    if not path.is_file():
        raise FileNotFoundError(path)
    args = dict(namespace=namespace, **kwargs)
    return GroupAction(scoped=True, actions=[
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                 launch_arguments=args.items())
    ])


def setup(context):
    namespace = '/' + LaunchConfiguration('namespace').perform(context).strip('/')
    if namespace == '/':
        raise ValueError('namespace에 로봇 이름을 지정하세요.')
    python = shutil.which('python3')
    if not python:
        raise RuntimeError('YOLO가 설치된 Python 가상환경을 활성화하세요.')
    webcam = ROOT / 'webcam_rccar_marker_v2.py'
    follower = ROOT / 'following/follow_rccar_v3_4.py'
    approach = ROOT / 'src/rokey_pjt/rokey_pjt/webcam_to_pose.py'
    map_yaml = ROOT / 'maps/turtlebot_map2.yaml'
    files = [webcam, follower, approach, map_yaml, ROOT / 'maps/turtlebot_map2.pgm',
             ROOT / 'maps/turtlebot_map2_homography_2.yaml',
             ROOT / 'yolo26s_default_best.pt', ROOT / 'etc/yolo26n_v3_best.pt']
    for path in files:
        if not path.is_file():
            raise FileNotFoundError(path)
    try:
        with open('/dev/tty', 'r') as tty:
            if os.tcgetpgrp(tty.fileno()) != os.getpgrp():
                raise RuntimeError('터미널에서 포그라운드로 실행하세요.')
    except OSError as error:
        raise RuntimeError('a, u, g 입력이 가능한 터미널에서 실행하세요.') from error

    actions = []
    if LaunchConfiguration('bringup').perform(context) == 'true':
        actions.extend([
            include('turtlebot4_navigation', 'localization.launch.py', namespace,
                    map=str(map_yaml)),
            include('turtlebot4_viz', 'view_navigation.launch.py', namespace),
            include('turtlebot4_navigation', 'nav2.launch.py', namespace),
        ])

    # ros2 자체의 Python 대신 사용자가 활성화한 환경에서 세 스크립트를 읽는다.
    ros_args = ['--ros-args', '-r', f'__ns:={namespace}']
    actions.extend([
        LogInfo(msg=f'{namespace} · {python} · 웹캠 V2 / 추종 V3.4 · 준비 후 a + Enter'),
        ExecuteProcess(name='webcam_v2', output='screen',
                       cmd=[python, '-u', str(webcam), *ros_args],
                       on_exit=[Shutdown(reason='웹캠 종료')]),
        ExecuteProcess(name='follow_v3_4', output='screen', sigterm_timeout='10',
                       cmd=[python, '-u', str(follower), *ros_args,
                            '-p', 'stage:=handoff', '-p', 'aligned:=true',
                            '-p', 'standoff:=0.8', '-p', 'search_turns:=3'],
                       on_exit=[Shutdown(reason='추종 노드 종료')]),
        # 접근 노드가 인계 후 정상 종료해도 나머지 노드는 계속 실행한다.
        ExecuteProcess(name='webcam_to_pose', output='screen', sigterm_timeout='10',
                       cmd=['/bin/bash', '-c', APPROACH_GATE, 'approach_gate',
                            python, '-u', str(approach), *ros_args,
                            '-p', 'auto_follow:=true', '-p', 'standoff:=0.3']),
    ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='/robot3',
                              description='TurtleBot4 namespace'),
        DeclareLaunchArgument('bringup', default_value='true', choices=['true', 'false'],
                              description='Start Localization, RViz and Nav2'),
        OpaqueFunction(function=setup),
    ])
