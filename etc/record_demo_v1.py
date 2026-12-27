#!/usr/bin/env python3
"""V1 · X11에서 클릭한 창 하나를 무음 MP4와 3초 간격 PNG로 기록한다.

python3 etc/record_demo_v1.py detect --seconds 15
ROS 토픽이나 카메라에 직접 연결하지 않는다. 녹화 중에는 창 크기를 유지한다.
"""
import argparse
from datetime import datetime
import os
from pathlib import Path
import re
import shutil
import subprocess


OUTPUT = Path(__file__).resolve().parents[1] / 'output' / 'rccar_live'


def find_ffmpeg():
    command = shutil.which('ffmpeg')
    if command:
        return command
    directory = Path.home() / '.cache/rokey-demo-v1/imageio_ffmpeg/binaries'
    for binary in directory.glob('ffmpeg-linux-*'):
        if os.access(binary, os.X_OK):
            return str(binary)
    raise RuntimeError('FFmpeg가 필요합니다. python3 -m pip install --target '
                       '~/.cache/rokey-demo-v1 imageio-ffmpeg')


def select_window():
    """xwininfo의 선택 결과를 읽고 바탕화면과 루트 창은 제외한다."""
    env = dict(os.environ, LC_ALL='C')
    print('녹화할 창 안쪽을 클릭하세요. 취소는 Ctrl+C입니다.', flush=True)
    info = subprocess.check_output(['xwininfo', '-stats'], env=env, text=True)
    root = subprocess.check_output(['xwininfo', '-root'], env=env, text=True)
    match = re.search(r'Window id: (0x[0-9a-fA-F]+)', info)
    if not match or match[0] + ' ' in root or int(match[1], 16) == 0:
        raise RuntimeError('프로그램 창을 선택하세요.')
    window = match[1]
    kind = subprocess.check_output(['xprop', '-id', window, '_NET_WM_WINDOW_TYPE'],
                                   env=env, text=True)
    if 'DESKTOP' in kind or 'DOCK' in kind or 'IsViewable' not in info:
        raise RuntimeError('화면에 보이는 프로그램 창을 선택하세요.')
    width = int(re.search(r'Width: (\d+)', info)[1])
    height = int(re.search(r'Height: (\d+)', info)[1])
    return window, f'{width}x{height}'


def record(ffmpeg, window, size, duration, directory):
    directory.mkdir(parents=True, exist_ok=False)
    print(f'{size} 창을 {duration}초 동안 녹화합니다. 저장 위치 {directory}', flush=True)
    # 선택한 창의 동일한 입력에서 두 가지 출력을 만든다.
    command = [
        ffmpeg, '-nostdin', '-loglevel', 'error', '-n', '-f', 'x11grab',
        '-framerate', '20', '-draw_mouse', '0', '-window_id', window,
        '-video_size', size, '-t', str(duration), '-i', os.environ['DISPLAY'],
        '-map', '0:v', '-vf', 'pad=ceil(iw/2)*2:ceil(ih/2)*2',
        '-c:v', 'libx264', '-threads', '2', '-preset', 'veryfast', '-crf', '18',
        '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(directory / 'video.mp4'),
        '-map', '0:v', '-vf', "select='isnan(prev_selected_t)+gte(t-prev_selected_t,3)'",
        '-fps_mode', 'vfr', '-threads', '1', str(directory / 'frame_%03d.png'),
    ]
    subprocess.run(command, check=True)
    if not (directory / 'frame_001.png').is_file():
        raise RuntimeError('캡처한 프레임이 없습니다.')
    print(f'저장 완료 · video.mp4 및 PNG {len(list(directory.glob("*.png")))}장')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', nargs='?', default='detect', help='저장 폴더에 붙일 단계 이름')
    parser.add_argument('--seconds', type=int, default=15, help='녹화 길이 (초)')
    args = parser.parse_args()
    if not re.fullmatch(r'[\w-]+', args.stage) or args.seconds <= 0:
        parser.error('단계 이름은 글자, 숫자, _, - 만 사용하고 녹화 길이는 양수로 입력하세요.')
    if not os.environ.get('DISPLAY') or os.getenv('XDG_SESSION_TYPE') == 'wayland':
        parser.error('X11 데스크톱 터미널에서 실행하세요.')
    try:
        ffmpeg = find_ffmpeg()
        window, size = select_window()
        name = datetime.now().strftime('%Y%m%d_%H%M%S') + '_' + args.stage
        record(ffmpeg, window, size, args.seconds, OUTPUT / name)
    except KeyboardInterrupt:
        print('녹화를 중단했습니다. 생성된 파일은 저장 폴더에서 확인하세요.')
        return 130
    except (RuntimeError, OSError, subprocess.CalledProcessError) as error:
        parser.exit(1, f'녹화 실패 · {error}\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
