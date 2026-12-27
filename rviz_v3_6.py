"""TurtleBot4 기본 Navigation 화면에 고정 마커 표시를 추가한다."""
import argparse
from pathlib import Path
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory
import yaml


# 실행 순서 · 기본 RViz 설정 읽기 → map 기준으로 마커 표시 추가 → 임시 파일로 RViz 실행
# webcam_markers에는 최초 RC카와 고정 더미의 도형이 담긴다. Nav2의 장애물 입력은 dummy_obstacle/fixed다.
def config(namespace):
    path = Path(get_package_share_directory('turtlebot4_viz')) / 'rviz/navigation.rviz'
    settings = yaml.safe_load(path.read_text())
    view = settings['Visualization Manager']
    view['Global Options']['Fixed Frame'] = 'map'
    view['Displays'].append({
        'Class': 'rviz_default_plugins/MarkerArray',
        'Name': 'Initial target and fixed dummy', 'Enabled': True, 'Value': True,
        'Topic': {'Value': namespace + '/webcam_markers', 'Depth': 1,
                  'Reliability Policy': 'Reliable', 'Durability Policy': 'Volatile'}})
    return settings


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--namespace', default='/robot3')
    ns = '/' + parser.parse_args().namespace.strip('/')
    if ns == '/':
        parser.error('로봇 namespace를 지정하세요.')
    # RViz가 종료될 때까지 임시 설정을 유지한다. 아래 TF 이름도 같은 로봇의 namespace에 맞춘다.
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / 'navigation.rviz'
        path.write_text(yaml.safe_dump(config(ns), sort_keys=False))
        raise SystemExit(subprocess.call(['rviz2', '-d', str(path), '--ros-args',
                                         '-r', '__ns:=' + ns, '-r', '/tf:=tf',
                                         '-r', '/tf_static:=tf_static']))
