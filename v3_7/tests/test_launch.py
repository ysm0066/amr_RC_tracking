"""실제 프로세스를 시작하지 않고 ROS가 해석한 모드별 실행 명령을 검사한다."""
from pathlib import Path
import runpy
from types import SimpleNamespace

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import pytest

launch = runpy.run_path(str(Path(__file__).resolve().parents[2] / 'rccar_v3_7.launch.py'))


def commands(**options):
    context = LaunchContext()
    context.launch_configurations.update(options)
    for action in launch['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    programs = launch['setup'](context)[1:]
    result = {}
    for program in programs:
        cmd = [context.perform_substitution(arg[0]) for arg in program.cmd]
        assert cmd[2] == '-m'
        result[cmd[3]] = cmd
    return result


@pytest.mark.parametrize('mode,names', [
    ('webcam', ['webcam']),
    ('detect', ['follower']),
    ('turn', ['follower']),
    ('follow', ['follower']),
    ('approach', ['webcam', 'approach']),
    ('auto', ['webcam', 'follower', 'approach']),
    ('full', ['webcam', 'follower', 'approach']),
])
def test_modes(mode, names):
    programs = commands(mode=mode, namespace='test')
    assert list(programs) == ['v3_7.' + name for name in names]
    assert all('__ns:=/test' in cmd for cmd in programs.values())
    for name in names:
        cmd = programs['v3_7.' + name]
        if name == 'approach':
            flag = 'approach_only' if mode == 'approach' else 'auto_follow'
            assert flag + ':=true' in cmd and 'standoff:=0.3' in cmd
        else:
            assert 'dummy_avoidance:=' + ('true' if mode == 'full' else 'false') in cmd
            assert 'show:=true' in cmd and 'confidence:=0.6' in cmd
        if name == 'follower':
            stage = 'handoff' if mode in ('auto', 'full') else mode
            assert {'stage:=' + stage, 'standoff:=0.8', 'search_turns:=3'} <= set(cmd)


def test_legacy_and_defaults():
    assert commands() == commands(mode='full') == commands(dummy_avoidance='true')
    assert commands(dummy_avoidance='false') == commands(mode='auto')


def test_parameters():
    programs = commands(mode='auto', approach_distance='1', follow_distance='1.2',
                        search_turns='1.5', confidence='0.7', show='false',
                        search_turn_speed='0.3', max_turn_speed='0.6')
    assert 'standoff:=1.0' in programs['v3_7.approach']
    assert {'search_turns:=1.5', 'standoff:=1.2', 'search_turn_speed:=0.3',
            'max_turn_speed:=0.6'} <= set(programs['v3_7.follower'])
    for name in ('webcam', 'follower'):
        assert {'confidence:=0.7', 'show:=false'} <= set(programs['v3_7.' + name])


@pytest.mark.parametrize('options', [
    dict(namespace='/'), dict(mode='unknown'), dict(mode='auto', dummy_avoidance='true'),
    dict(approach_distance='0.29'), dict(follow_distance='4.1'), dict(search_turns='0'),
    dict(confidence='nan'), dict(show='maybe'), dict(max_turn_speed='inf'),
    dict(search_turn_speed='0.51'),
])
def test_invalid(options):
    with pytest.raises((ValueError, RuntimeError)):
        commands(**options)


def test_exit():
    context = LaunchContext()
    assert not launch['approach_exit'](SimpleNamespace(returncode=0), context)
    assert launch['approach_exit'](SimpleNamespace(returncode=1), context)


def test_single_camera_files(tmp_path, monkeypatch):
    # 다른 쪽 카메라의 모델이나 보정 파일이 없는 PC에서도 단독 실습이 가능해야 한다.
    monkeypatch.setitem(launch['setup'].__globals__, 'ROOT', tmp_path)
    for name in ['follower', 'vision', 'sensors', 'tracking', 'dummy', 'navigation']:
        path = tmp_path / 'v3_7' / (name + '.py')
        path.parent.mkdir(exist_ok=True)
        path.touch()
    (tmp_path / 'etc').mkdir()
    (tmp_path / 'etc/yolo26n_v3_best.pt').touch()
    assert list(commands(mode='detect')) == ['v3_7.follower']
    with pytest.raises(FileNotFoundError):
        commands(mode='auto')
