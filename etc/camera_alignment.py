"""RGB/Depth 위치 비교 도구. 기본 실행은 ROS와 연결되지 않는 연습 화면입니다.

python3 camera_alignment.py
python3 camera_alignment.py --live
실제 적용은 별도의 처리 코드에서 선택한 후보를 읽고 warp_depth()를 호출할 때만 이뤄집니다.
"""
import argparse
from datetime import datetime
from pathlib import Path
import time
import tkinter as tk
from tkinter import messagebox, ttk

import cv2
import numpy as np
from PIL import Image, ImageTk
import yaml


RGB = '/robot3/oakd/rgb/image_raw/compressed'
DEPTH = '/robot3/oakd/stereo/image_raw/compressedDepth'
OUTPUT = Path(__file__).resolve().parent / 'alignment_candidates'
SIZE = (640, 480)
DEFAULTS = (0, 0, 1000, 100)


def warp_depth(depth, offset_x, offset_y, scale):
    """Depth를 영상 중심 기준으로 확대/축소한 뒤 이동. 입력은 변경하지 않음."""
    h, w = depth.shape
    matrix = cv2.getRotationMatrix2D(((w - 1) / 2, (h - 1) / 2), 0, scale)
    matrix[:, 2] += (offset_x, offset_y)
    return cv2.warpAffine(depth, matrix, (w, h), flags=cv2.INTER_NEAREST,
                          borderMode=cv2.BORDER_CONSTANT, borderValue=0)


def decode(rgb, depth):
    # robot3에서 확인한 JPEG와 16UC1 compressedDepth PNG만 지원한다.
    # compressedDepth는 PNG 앞에 12바이트 헤더가 붙는다.
    if not rgb.data or not depth.data:
        raise ValueError('빈 영상 메시지')
    if not depth.format.startswith('16UC1') or 'compressedDepth' not in depth.format:
        raise ValueError('16UC1 compressedDepth 형식이 필요합니다')
    buf = bytes(depth.data)
    start = buf.find(b'\x89PNG\r\n\x1a\n', 0, 20)
    if start not in (0, 12):
        raise ValueError('깊이 PNG 헤더를 찾을 수 없습니다')
    color = cv2.imdecode(np.frombuffer(rgb.data, np.uint8), cv2.IMREAD_COLOR)
    z = cv2.imdecode(np.frombuffer(buf, np.uint8, offset=start), cv2.IMREAD_UNCHANGED)
    if color is None or z is None or z.dtype != np.uint16:
        raise ValueError('영상 디코딩 실패')
    if color.shape[:2] != z.shape or z.shape != SIZE[::-1]:
        raise ValueError('두 영상이 모두 640×480이어야 합니다')
    return color, z


def demo_pair():
    color = np.full((480, 640, 3), (54, 45, 33), np.uint8)
    z = np.full((480, 640), 3500, np.uint16)
    for x, y, w, h, distance in [(65, 130, 130, 225, 900), (260, 80, 290, 200, 1800),
                                   (355, 320, 210, 95, 1250)]:
        cv2.rectangle(color, (x, y), (x+w, y+h), (132, 182, 234), -1)
        cv2.rectangle(z, (x+16, y-8), (x+w+16, y+h-8), distance, -1)
    return color, z


def contours(color, depth):
    gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
    rgb = cv2.Canny(cv2.GaussianBlur(gray, (5, 5), 1.3), 55, 130)
    # 가까운 깊이에서는 10cm, 먼 배경에서는 8% 이상의 단차만 강조한다.
    z = cv2.medianBlur(depth, 5)
    mask = np.zeros(z.shape, np.uint8)
    for a, b, dst in ((z[:-1], z[1:], mask[1:]), (z[:, :-1], z[:, 1:], mask[:, 1:])):
        near = np.minimum(a, b)
        dst[:] |= (near > 0) & (cv2.absdiff(a, b) >= np.maximum(100, near * .08))
    # 짧은 점 노이즈 제거. 이 처리는 화면 비교용이고 원본 거리값에는 적용하지 않는다.
    _, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    keep = stats[:, cv2.CC_STAT_AREA] >= 10
    keep[0] = False
    return rgb, keep[labels].astype(np.uint8)


def compare(color, z, lines, crop, x, y, scale, alpha, edges, before):
    rgb, depth = lines
    u, v, w, h = crop
    roi = np.s_[v:v+h, u:u+w]
    moved = warp_depth(depth, x, y, scale)
    base = color[roi]
    if edges:
        out = cv2.convertScaleAbs(base, alpha=.46)
        orange = rgb[roi] > 0
        cyan = (depth if before else moved)[roi] > 0
        out[orange] = (0, 154, 255)
        layer = out.copy()
        layer[cyan] = (255, 230, 0)
        layer[cyan & orange] = (255, 255, 255)
        out = cv2.addWeighted(out, 1-alpha, layer, alpha, 0)
    else:
        d = (z if before else warp_depth(z, x, y, scale))[roi]
        layer = cv2.applyColorMap(np.minimum(d // 16, 255).astype('uint8'), cv2.COLORMAP_TURBO)
        out = cv2.addWeighted(base, 1-alpha, layer, alpha, 0)
        out[d == 0] = base[d == 0]
    # 같은 RGB 경계점을 기준으로 비교한다. 배경 무늬에도 반응하므로 참고용이다.
    def proximity(mask):
        near = cv2.dilate(mask, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7)))
        return np.mean(near[roi][rgb[roi] > 0])
    if w == SIZE[0]:
        note = '물체 모서리를 클릭하면 4배 확대합니다. 다시 클릭하면 전체 화면으로 돌아갑니다.'
    elif np.count_nonzero(rgb[roi]) < 30 or max(depth[roi].sum(), moved[roi].sum()) < 30:
        note = '비교할 경계가 부족합니다. 배경과 거리가 떨어진 물체의 모서리를 선택하세요.'
    else:
        note = (f'선택 영역에서 Depth 선과 3px 이내인 RGB 선 비율   '
                f'보정 전 {proximity(depth):.0%}   →   현재 값 {proximity(moved):.0%}   (참고용)')
    return cv2.resize(out, SIZE, interpolation=cv2.INTER_NEAREST), note


def save_candidate(folder, x, y, scale, delta_ms):
    data = dict(offset_x=x, offset_y=y, scale=scale, width=640, height=480,
                transform='depth_to_rgb_center_scale_then_translate',
                rgb_topic=RGB, depth_topic=DEPTH, stamp_gap_ms=round(delta_ms, 3))
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / datetime.now().strftime('candidate_%Y%m%d_%H%M%S_%f.yaml')
    with path.open('x', encoding='utf-8') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    return path


class Preview:
    def __init__(self, root, live):
        self.root = root
        self.live = live
        self.frozen = False
        self.pair = None if live else demo_pair()
        self.delta = 0
        self.last = 0
        self.dirty = True
        self.error = ''
        root.title('RGB + Depth  |  위치 비교 미리보기')
        root.resizable(False, False)
        body = ttk.Frame(root, padding=12)
        body.pack()
        self.status = ttk.Label(body, font=('Sans', 11, 'bold'))
        self.status.pack(anchor='w', pady=(0, 8))
        row = ttk.Frame(body)
        row.pack()
        self.canvas = tk.Canvas(row, width=640, height=480, bg='#172333', highlightthickness=0)
        self.canvas.pack(side='left')
        self.item = self.canvas.create_image(0, 0, anchor='nw')
        self.hint = self.canvas.create_text(320, 240, fill='white', justify='center',
                                            text='RGB와 Depth 수신 대기 중…')
        panel = ttk.Frame(row, padding=(16, 0, 0, 0))
        panel.pack(side='left', fill='y')
        self.crop = (0, 0, *SIZE)
        self.lines = None
        self.canvas.bind('<Button-1>', self.focus_area)
        self.controls = []
        for label, lo, hi in [('X 이동 (px)   + 오른쪽', -120, 120),
                              ('Y 이동 (px)   + 아래쪽', -120, 120),
                              ('배율 (1000 = 1.000배)', 800, 1200),
                              ('Depth 불투명도 (%)', 0, 100)]:
            control = tk.Scale(panel, label=label, from_=lo, to=hi, length=232,
                               orient='horizontal', command=self.refresh)
            control.pack(fill='x')
            self.controls.append(control)
        self.edges = tk.BooleanVar(value=True)
        ttk.Checkbutton(panel, text='두 영상의 윤곽선 비교', variable=self.edges,
                        command=self.refresh).pack(anchor='w', pady=6)
        self.before = tk.BooleanVar(value=False)
        ttk.Checkbutton(panel, text='보정 전 보기 (저장 잠금)', variable=self.before,
                        command=self.refresh).pack(anchor='w', pady=(0, 5))
        self.freeze = ttk.Button(panel, text='화면 고정', command=self.pause)
        self.freeze.pack(fill='x')
        ttk.Button(panel, text='초기화', command=self.reset).pack(fill='x', pady=5)
        self.save = ttk.Button(panel, text='후보 YAML 저장…', command=self.export)
        self.save.pack(fill='x')
        self.values = ttk.Label(panel)
        self.values.pack(pady=6)
        self.note = ttk.Label(body, font=('Sans', 10, 'bold'))
        self.note.pack(anchor='w', pady=(6, 0))
        ttk.Label(body, text='주황색 = RGB 경계     하늘색 = Depth 경계     흰색 = 같은 픽셀     |     영상을 클릭해 확대·복귀').pack(anchor='w')
        ttk.Label(body, text=('화면 고정 후 저장 가능  ·  자동 적용 없음  ·  창을 닫으면 종료'
                             if live else '연습용 합성 영상  ·  정답 X = -16, Y = +8, 배율 = 1.000  ·  저장 및 ROS 연결 없음')
                  ).pack(anchor='w', pady=(8, 0))
        self.reset()
        if live:
            self.connect()
        self.tick()

    def connect(self):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage
        from message_filters import Subscriber, ApproximateTimeSynchronizer
        self.ros = rclpy
        self.node = rclpy.create_node('alignment_preview', enable_rosout=False,
                                      start_parameter_services=False)
        self.inputs = [Subscriber(self.node, CompressedImage, t, qos_profile=qos_profile_sensor_data)
                       for t in (RGB, DEPTH)]
        self.counts = [0, 0]
        self.arrival = [0.0, 0.0]
        self.matched = 0
        for index, stream in enumerate(self.inputs):
            stream.registerCallback(self.track, index)
        # Depth 전송이 수 초 늦어져도 RGB 30 FPS 기준 약 10초의 압축 프레임을 보관한다.
        # 두 영상의 촬영 시각 차이는 기존대로 60 ms 미만만 허용한다.
        self.sync = ApproximateTimeSynchronizer(self.inputs, queue_size=300, slop=0.06)
        self.sync.registerCallback(self.receive)

    def track(self, msg, index):
        self.counts[index] += 1
        self.arrival[index] = time.monotonic()

    def receive(self, rgb, depth):
        if self.frozen:
            return
        try:
            self.pair = decode(rgb, depth)
            self.lines = None
        except (ValueError, cv2.error) as exc:
            self.error = str(exc).splitlines()[0][:70]
            return
        a, b = rgb.header.stamp, depth.header.stamp
        self.delta = abs((a.sec-b.sec)*10**9 + a.nanosec-b.nanosec) / 1e6
        self.last = time.monotonic()
        self.matched += 1
        self.error = ''
        self.refresh()

    def refresh(self, *_):
        self.dirty = True

    def focus_area(self, event):
        if self.pair is None:
            return
        if self.crop[2] == SIZE[0]:
            if self.live and not self.frozen:
                self.pause()
                if not self.frozen:
                    return
            self.crop = (max(0, min(480, event.x-80)), max(0, min(360, event.y-60)), 160, 120)
        else:
            self.crop = (0, 0, *SIZE)
        self.refresh()

    def reset(self):
        self.before.set(False)
        for slider, value in zip(self.controls, DEFAULTS):
            slider.set(value)
        self.refresh()

    def pause(self):
        if not self.frozen and (self.pair is None or time.monotonic()-self.last > 2):
            return
        self.frozen = not self.frozen
        self.freeze.config(text='실시간으로 돌아가기' if self.frozen else '화면 고정')

    def export(self):
        if self.before.get() or not (self.live and self.frozen and self.pair is not None):
            return
        x, y, zoom, _ = [s.get() for s in self.controls]
        if not messagebox.askyesno('후보 파일만 저장', f'X {x:+d}px   Y {y:+d}px   배율 {zoom/1000:.3f}'
                f'\n\n{OUTPUT}\n\n새 YAML 파일 하나만 저장합니다. 로봇 설정은 변경되지 않습니다.'):
            return
        try:
            path = save_candidate(OUTPUT, x, y, zoom/1000, self.delta)
        except OSError as exc:
            messagebox.showerror('저장 실패', str(exc))
            return
        print(path, flush=True)
        messagebox.showinfo('저장 완료', f'{path}\n\n후보 파일을 저장했습니다. 자동 적용되지 않습니다.')

    def tick(self):
        if self.live:
            for _ in range(4):
                self.ros.spin_once(self.node, timeout_sec=0)
        fresh = self.pair is not None and time.monotonic()-self.last <= 2
        self.freeze.config(state='normal' if self.live and (fresh or self.frozen) else 'disabled')
        self.save.config(state='normal' if self.live and self.frozen and not self.before.get() else 'disabled')
        state = '연습 모드'
        if self.live:
            state = '화면 고정' if self.frozen else ('수신 중' if fresh else '대기 중')
            state += f'   |   RGB {self.counts[0]}   Depth {self.counts[1]}   매칭 {self.matched}쌍'
            if self.pair is not None:
                state += f'   |   RGB / Depth 시간 차이 {self.delta:.1f} ms'
            if not self.frozen and not fresh:
                missing = [name for name, t in zip(('RGB', 'Depth'), self.arrival)
                           if time.monotonic() - t > 2]
                hint = (' / '.join(missing) + ' 수신 대기 중' if missing else
                        self.error or '촬영 시각이 60 ms 이내인 영상 짝을 찾는 중')
                self.canvas.itemconfig(self.hint, text=hint + '\n표시된 화면은 실시간이 아닙니다')
        self.status.config(text=state)
        if self.pair is not None and self.dirty:
            x, y, zoom, opacity = [s.get() for s in self.controls]
            color, depth = self.pair
            if self.lines is None:
                self.lines = contours(color, depth)
            out, note = compare(color, depth, self.lines, self.crop, x, y, zoom/1000,
                                opacity/100, self.edges.get(), self.before.get())
            self.note.config(text=note)
            self.photo = ImageTk.PhotoImage(Image.fromarray(cv2.cvtColor(out, cv2.COLOR_BGR2RGB)))
            self.canvas.itemconfig(self.item, image=self.photo)
            self.values.config(text='보정 전 표시 중' if self.before.get() else f'X {x:+d}   Y {y:+d}   ×{zoom/1000:.3f}')
            self.dirty = False
        if not self.live or fresh or self.frozen:
            self.canvas.itemconfig(self.hint, text='')
        self.root.after(25, self.tick)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--live', action='store_true', help='robot3 카메라 읽기 전용 구독')
    args = parser.parse_args()
    root = tk.Tk()
    if args.live:
        import rclpy
        rclpy.init(args=[])
    try:
        app = Preview(root, args.live)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if args.live:
            if 'app' in globals() and hasattr(app, 'node'):
                app.node.destroy_node()
            rclpy.try_shutdown()
