"""외부 Localization, RViz, Nav2가 준비된 뒤 실행하는 자동 출동 V3.5.

ros2 launch ./rccar_v3_5.launch.py
주의: 화면에 차가 이미 있으면 준비 즉시 언도킹·주행할 수 있다.
재시작 전 기존 추종/웹캠 노드와 다른 주행 목표를 종료한다.
"""
from pathlib import Path
import shutil

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration

ROOT = Path(__file__).resolve().parent


def approach_exit(event, context):
    # 인계 성공 후에는 접근 프로세스만 끝나고 추종이 계속된다.
    if event.returncode != 0 and not context.is_shutdown:
        return [Shutdown(reason='자동 접근 중단 · 직전 오류와 로봇 정지 상태 확인')]
    return []


def setup(context):
    namespace = '/' + LaunchConfiguration('namespace').perform(context).strip('/')
    if namespace == '/':
        raise ValueError('로봇 namespace를 지정하세요.')
    python = shutil.which('python3')
    if not python:
        raise RuntimeError('YOLO가 설치된 Python 환경을 활성화하세요.')

    webcam = ROOT / 'webcam_rccar_marker_v2.py'
    follower = ROOT / 'following/follow_rccar_v3_4.py'
    approach = ROOT / 'src/rokey_pjt/rokey_pjt/webcam_to_pose_v3_5.py'
    for path in (webcam, follower, approach, approach.with_name('webcam_to_pose.py'),
                 ROOT / 'maps/turtlebot_map2.yaml', ROOT / 'maps/turtlebot_map2.pgm',
                 ROOT / 'maps/turtlebot_map2_homography_2.yaml',
                 ROOT / 'yolo26s_default_best.pt', ROOT / 'etc/yolo26n_v3_best.pt'):
        if not path.is_file():
            raise FileNotFoundError(path)

    # 가상환경 Python으로 프로젝트의 세 프로그램만 실행한다. 재출동은 수동 재실행한다.
    args = ['--ros-args', '-r', f'__ns:={namespace}']
    return [
        LogInfo(msg=f'{namespace} · 자동 출동 V3.5 · 웹캠 LOCKED 후 별도 승인 없이 이동'),
        ExecuteProcess(name='webcam_v2', output='screen',
                       cmd=[python, '-u', str(webcam), *args],
                       on_exit=[Shutdown(reason='웹캠 종료')]),
        ExecuteProcess(name='follow_v3_4', output='screen', sigterm_timeout='10',
                       cmd=[python, '-u', str(follower), *args, '-p', 'stage:=handoff',
                            '-p', 'aligned:=true', '-p', 'standoff:=0.8', '-p', 'search_turns:=3'],
                       on_exit=[Shutdown(reason='추종 종료')]),
        ExecuteProcess(name='auto_approach_v3_5', output='screen', sigterm_timeout='10',
                       cmd=[python, '-u', str(approach), *args,
                            '-p', 'auto_follow:=true', '-p', 'standoff:=0.3'],
                       on_exit=approach_exit),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='/robot3'),
        OpaqueFunction(function=setup),
    ])
