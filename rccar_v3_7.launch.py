"""V3.7 실행 모드 선택. 예시 명령은 README_V3_7.md 참고.

ros2 launch ./rccar_v3_7.launch.py mode:=detect
주의! approach, auto, full은 웹캠에서 차가 확인되면 자동 출발할 수 있다.
"""
from pathlib import Path
import shutil

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, Shutdown
from launch.substitutions import EqualsSubstitution, IfElseSubstitution, LaunchConfiguration
from rclpy.validate_namespace import validate_namespace

ROOT = Path(__file__).resolve().parent
MODES = ['webcam', 'detect', 'turn', 'follow', 'approach', 'auto', 'full']


def approach_exit(event, context):
    # auto/full에서 접근 성공은 추종으로 인계했다는 뜻이다. 실패할 때만 전체를 종료한다.
    if event.returncode != 0 and not context.is_shutdown:
        return [Shutdown(reason='자동 접근 중단 · 직전 오류와 로봇 정지 상태 확인')]
    return []


def setup(context):
    # 1. launch 인자는 문자열이다. 노드를 하나라도 시작하기 전에 모든 값을 확인한다.
    def value(name):
        return LaunchConfiguration(name).perform(context)

    mode = value('mode')
    namespace = '/' + value('namespace').strip('/')
    if namespace == '/':
        raise ValueError('로봇 namespace를 지정하세요.')
    validate_namespace(namespace)
    show = value('show')
    dummy = 'true' if mode == 'full' else 'false'
    if value('dummy_avoidance') not in ('mode', dummy):
        raise ValueError('mode와 dummy_avoidance가 충돌합니다. 더미 회피는 mode:=full을 사용하세요.')

    approach_distance = float(value('approach_distance'))
    follow_distance = float(value('follow_distance'))
    confidence = float(value('confidence'))
    turns = float(value('search_turns'))
    search_speed = float(value('search_turn_speed'))
    max_turn = float(value('max_turn_speed'))
    if not 0.30 <= approach_distance <= 2.0:
        raise ValueError('0.30 <= approach_distance <= 2.0 m')
    if not 0.60 <= follow_distance <= 4.0:
        raise ValueError('0.60 <= follow_distance <= 4.0 m')
    if not 0 < confidence <= 1:
        raise ValueError('0 < confidence <= 1')
    if not 0 < turns <= 3:
        raise ValueError('0 < search_turns <= 3 바퀴')
    if not 0 < search_speed <= 0.5:
        raise ValueError('0 < search_turn_speed <= 0.5 rad/s')
    if not 0 < max_turn <= 1:
        raise ValueError('0 < max_turn_speed <= 1.0 rad/s')

    # 2. 모드별로 필요한 프로그램만 선택한다. 예를 들어 detect는 웹캠 보정 파일이 없어도 된다.
    handoff = mode in ('auto', 'full')
    use_approach = mode == 'approach' or handoff
    use_webcam = mode == 'webcam' or use_approach
    use_follower = mode in ('detect', 'turn', 'follow') or handoff

    files = []
    if use_webcam:
        files += ['v3_7/webcam.py', 'homography_calibration.py', 'yolo26s_default_best.pt',
                  'maps/turtlebot_map2.yaml', 'maps/turtlebot_map2.pgm',
                  'maps/turtlebot_map2_homography_2.yaml']
    if use_follower:
        files += ['v3_7/follower.py', 'v3_7/vision.py', 'v3_7/sensors.py', 'v3_7/tracking.py',
                  'v3_7/dummy.py', 'v3_7/navigation.py', 'etc/yolo26n_v3_best.pt']
    if use_approach:
        files.append('v3_7/approach.py')
    for path in files:
        if not (ROOT / path).is_file():
            raise FileNotFoundError(ROOT / path)

    # 3. 세 프로그램은 같은 로봇의 토픽을 사용한다. -p 뒤에 각 노드의 파라미터를 붙인다.
    python = shutil.which('python3')
    if not python:
        raise RuntimeError('YOLO가 설치된 Python 환경을 활성화하세요.')

    def program(name, params, on_exit):
        cmd = [python, '-u', '-m', 'v3_7.' + name, '--ros-args', '-r', f'__ns:={namespace}']
        for param in params:
            cmd.extend(['-p', param])
        return ExecuteProcess(name=name + '_v3_7', cmd=cmd, cwd=str(ROOT), output='screen',
                              sigterm_timeout='10', on_exit=on_exit)

    notice = '영상 확인 전용'
    if use_approach:
        notice = '웹캠 LOCKED 후 별도 승인 없이 이동 가능'
    elif mode in ('turn', 'follow'):
        notice = 'follow_event start 대기'
    actions = [LogInfo(msg=f'{namespace} · V3.7 {mode} · 더미={dummy} · {notice}')]

    # 두 카메라가 같은 신뢰도 기준을 사용한다. show는 OpenCV 창만 제어한다.
    camera = [f'show:={show}', f'confidence:={confidence}', f'dummy_avoidance:={dummy}']
    if use_webcam:
        actions.append(program('webcam', camera, [Shutdown(reason='웹캠 종료')]))
    if use_follower:
        # 수동 모드는 자신의 이름을 stage로 쓴다. 자동 모드는 접근 노드의 인계 요청을 기다린다.
        stage = 'handoff' if handoff else mode
        params = camera + [f'stage:={stage}', 'aligned:=true', f'standoff:={follow_distance}',
                           f'search_turns:={turns:g}', f'search_turn_speed:={search_speed}',
                           f'max_turn_speed:={max_turn}']
        actions.append(program('follower', params, [Shutdown(reason='추종 종료')]))
    if use_approach:
        # 두 노드 모두 거리 이름은 standoff다. 접근과 추종에는 각각 다른 값을 전달한다.
        # 접근 전용은 도착 후 웹캠도 닫는다. auto/full은 추종과 더미 발행을 계속한다.
        behavior = 'auto_follow:=true' if handoff else 'approach_only:=true'
        on_exit = approach_exit if handoff else [Shutdown(reason='접근 전용 실행 종료')]
        actions.append(program('approach', [behavior, f'standoff:={approach_distance}'], on_exit))
    return actions


def generate_launch_description():
    # 이전 실행 명령도 지원한다. 아무 인자가 없으면 기존 V3.7처럼 full이다.
    legacy_off = EqualsSubstitution(LaunchConfiguration('dummy_avoidance'), 'false')
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='/robot3', description='로봇 이름 공간'),
        DeclareLaunchArgument('dummy_avoidance', default_value='mode', choices=['mode', 'true', 'false'],
                              description='이전 명령 호환용. 보통 mode만 지정한다.'),
        DeclareLaunchArgument('mode', default_value=IfElseSubstitution(legacy_off, 'auto', 'full'),
                              choices=MODES, description='기본 full. approach, auto, full은 자동 출발 가능'),
        DeclareLaunchArgument('approach_distance', default_value='0.3', description='최초 접근 반경 0.30~2.0 m'),
        DeclareLaunchArgument('follow_distance', default_value='0.8', description='추종 거리 0.60~4.0 m'),
        DeclareLaunchArgument('search_turns', default_value='3', description='탐색 회전 수 (0, 3]'),
        DeclareLaunchArgument('search_turn_speed', default_value='0.25', description='탐색 속도 (0, 0.5] rad/s'),
        DeclareLaunchArgument('max_turn_speed', default_value='0.4', description='정렬 회전 상한 (0, 1] rad/s'),
        DeclareLaunchArgument('confidence', default_value='0.6', description='YOLO 검출 신뢰도 (0, 1]'),
        DeclareLaunchArgument('show', default_value='true', choices=['true', 'false'],
                              description='웹캠과 OAK-D 영상 창 표시'),
        OpaqueFunction(function=setup),
    ])
