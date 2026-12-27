"""기존 Nav2 설정을 보존하고 두 비용지도에 더미 레이어를 추가한다."""
import argparse
from pathlib import Path

import yaml


# 이 도구는 주행 전에 실행한다. 전달받은 설정 사전을 수정하고 나중에 별도 YAML로 저장한다.
def configure(params, namespace, radius, hold):
    if not namespace.strip('/') or not (0 < radius <= 2 and 0 < hold <= 120):
        raise ValueError('namespace, radius 또는 hold 값 확인')
    for name in ('global_costmap', 'local_costmap'):
        grid = params[name][name]['ros__parameters']
        # 전역은 경로 계획, 지역은 가까운 장애물 대응에 쓰인다. 두 곳에서 팽창 처리 전에 더미를 넣어야 주변에도 비용이 붙는다.
        layers = grid['plugins']
        if 'dummy_layer' not in layers:
            layers.insert(layers.index('inflation_layer'), 'dummy_layer')
        # plugins.xml의 type과 plugin 이름이 일치해야 Nav2가 클래스를 불러온다.
        # 아래 topic은 기본 이름이다. C++에서 /fixed를 붙인 토픽도 함께 구독한다.
        grid['dummy_layer'] = {
            'plugin': 'dummy_layer_v3_6::DummyLayer',
            'topic': '/' + namespace.strip('/') + '/dummy_obstacle',
            'radius': float(radius), 'hold_seconds': float(hold)}
    return params


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--namespace', default='/robot3')
    # radius는 장애물 원의 반경(m), hold는 마지막 메시지를 유지할 시간(초)이다.
    parser.add_argument('--radius', type=float, default=0.18)
    parser.add_argument('--hold', type=float, default=8.)
    args = parser.parse_args()
    config = configure(yaml.safe_load(args.source.read_text()), args.namespace,
                       args.radius, args.hold)
    # x 모드는 같은 이름의 파일이 있을 때 실패한다. 기존 설정을 실수로 덮어쓰지 않기 위한 선택이다.
    with args.output.open('x') as out:
        yaml.safe_dump(config, out, sort_keys=False)
