"""TurtleBot 4 RGB 촬영기. 실행 예: python3 turtlebot_camera.py --robot robot3"""
import argparse
from datetime import datetime
from io import BytesIO
import math
from pathlib import Path
import re
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from PIL import Image, ImageTk
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage


STALE_SECONDS = 2.0
BASE = Path(__file__).resolve().parent / 'captures'


def decode(data):
    """원본 바이트는 유지하고 미리보기만 RGB로 변환한다."""
    with Image.open(BytesIO(data), formats=('JPEG', 'PNG')) as image:
        ext = 'jpg' if image.format == 'JPEG' else 'png'
        return image.convert('RGB'), ext


def save_photo(folder, robot, data, ext):
    folder.mkdir(parents=True, exist_ok=True)
    name = datetime.now().strftime(f'{robot}_%Y%m%d_%H%M%S_%f.{ext}')
    path = folder / name
    with path.open('xb') as f:
        f.write(data)
    return path


class Camera:
    def __init__(self, root, node, robot, folder):
        self.root, self.node = root, node
        self.robot, self.folder = robot, folder
        self.topic = f'/{robot}/oakd/rgb/image_raw/compressed'
        self.frame = None
        self.saved_frame = None
        self.count = 0
        self.last = None
        self.size = ''
        self.issue = ''
        self.auto = False
        self.side = min(704, root.winfo_screenheight()-310, root.winfo_screenwidth()-60)
        self.side = max(320, self.side)
        root.title(f'TurtleBot 4   |   {robot} RGB 사진 촬영')
        root.resizable(False, False)
        main = ttk.Frame(root, padding=12)
        main.pack()
        self.status = ttk.Label(main, font=('Sans', 11, 'bold'))
        self.status.pack(anchor='w')
        ttk.Label(main, text=self.topic).pack(anchor='w', pady=(2, 8))
        self.canvas = tk.Canvas(main, width=self.side, height=self.side,
                                highlightthickness=0, bg='#101c29')
        self.canvas.pack()
        center = self.side // 2
        self.image = self.canvas.create_image(center, center)
        self.hint = self.canvas.create_text(center, center, text='영상 연결 중…',
                                             fill='white', font=('Sans', 13))
        timer = ttk.Frame(main)
        timer.pack(fill='x', pady=(10, 0))
        self.settings = []
        for label, default in [('간격 (초)', '1'), ('장수', '60')]:
            ttk.Label(timer, text=label).pack(side='left')
            entry = ttk.Entry(timer, width=6)
            entry.insert(0, default)
            entry.pack(side='left', padx=(5, 12))
            self.settings.append(entry)
        self.toggle = ttk.Button(timer, text='자동 촬영 시작', command=self.toggle_auto)
        self.toggle.pack(side='right')
        self.progress = ttk.Label(main, foreground='#004e93', font=('Sans', 10, 'bold'))
        self.progress.pack(anchor='w', pady=(4, 0))
        self.progress.config(text='시작을 누르면 3초 뒤부터 설정한 간격으로 저장합니다.')
        bar = ttk.Frame(main)
        bar.pack(fill='x', pady=(10, 4))
        self.button = ttk.Button(bar, text='사진 촬영  [Space]', command=self.capture,
                                 state='disabled')
        self.button.pack(side='left')
        self.folder_button = ttk.Button(bar, text='저장 폴더 선택', command=self.choose)
        self.folder_button.pack(side='left', padx=8)
        ttk.Button(bar, text='종료  [Esc]', command=root.destroy).pack(side='right')
        self.location = ttk.Label(main, wraplength=self.side)
        self.location.pack(anchor='w')
        self.show_folder()
        self.notice = ttk.Label(main, foreground='#006450', wraplength=self.side)
        self.notice.pack(anchor='w', pady=(3,0))
        self.notice.config(text='촬영 버튼이나 스페이스바를 누르면 한 장씩 저장합니다.')
        # 버튼에 포커스가 있어도 Space가 중복 실행되지 않도록 위젯 단계에서 처리한다.
        for widget in (root, self.toggle, *bar.winfo_children()):
            widget.bind('<KeyPress-space>', self.space)
        root.bind('<Escape>', lambda event: root.destroy())
        self.last_key = 0.0
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub = node.create_subscription(CompressedImage, self.topic, self.receive, qos)
        self.tick()

    def space(self, event):
        now = time.monotonic()
        if not self.auto and now - self.last_key > .3:
            self.capture()
        self.last_key = now
        return 'break'

    def show_folder(self):
        self.location.config(text=f'저장 위치   {self.folder}')

    def choose(self):
        folder = filedialog.askdirectory(parent=self.root, title='사진 저장 폴더 선택',
                                        initialdir=self.folder if self.folder.is_dir() else Path.home())
        if folder:
            self.folder = Path(folder)
            self.show_folder()

    def receive(self, msg):
        if self.auto and not self.fresh():
            self.stop_auto('수신 중단')
        data = bytes(msg.data)
        try:
            preview, ext = decode(data)
        except (OSError, ValueError, SyntaxError, Image.DecompressionBombError):
            self.issue = '영상을 읽을 수 없습니다. 새 프레임을 기다립니다.'
            self.update_state()
            return
        self.issue = ''
        self.size = f'{preview.width} × {preview.height}'
        preview.thumbnail((self.side, self.side), Image.Resampling.BILINEAR)
        self.photo = ImageTk.PhotoImage(preview)
        self.canvas.itemconfigure(self.image, image=self.photo)
        self.frame = (data, ext)
        self.last = time.monotonic()
        # 예약 시각 이후 도착한 새 프레임만 사용한다. 밀린 장수는 몰아서 저장하지 않는다.
        if self.auto and self.last >= self.next_shot:
            self.capture()
        self.update_state()

    def toggle_auto(self):
        if self.auto:
            self.stop_auto('사용자 중지')
            return
        if not self.fresh():
            return
        try:
            interval = float(self.settings[0].get())
            limit = int(self.settings[1].get())
            if not 0.1 <= interval <= 3600 or not 1 <= limit <= 10000:
                raise ValueError
        except ValueError:
            messagebox.showwarning('입력 확인', '간격은 0.1~3600초, 장수는 1~10000 사이의 정수로 입력하세요.',
                                   parent=self.root)
            return
        self.interval, self.limit = interval, limit
        self.taken = 0
        self.next_shot = time.monotonic() + 3
        self.auto = True
        for widget in [*self.settings, self.folder_button]:
            widget.config(state='disabled')
        self.toggle.config(text='자동 촬영 중지')
        self.update_state()

    def stop_auto(self, reason):
        self.auto = False
        self.progress.config(text=f'{reason}  ·  {self.taken} / {self.limit}장 저장')
        for widget in [*self.settings, self.folder_button]:
            widget.config(state='normal')
        self.toggle.config(text='자동 촬영 시작')

    def fresh(self):
        return self.last is not None and not self.issue and time.monotonic()-self.last < STALE_SECONDS

    def update_state(self):
        ok = self.fresh()
        if self.auto and not ok:
            self.stop_auto('수신 중단')
        if self.auto:
            left = max(0, math.ceil(self.next_shot - time.monotonic()))
            self.progress.config(text=f'자동 촬영   {self.taken} / {self.limit}장    ·    다음 사진까지 {left}초')
        self.toggle.config(state='normal' if ok else 'disabled')
        self.button.config(state='normal' if ok and not self.auto and self.saved_frame is not self.frame else 'disabled')
        self.canvas.itemconfigure(self.image, state='normal' if ok else 'hidden')
        hint = self.issue or ('RGB 수신 대기 중' if self.last is None else '수신 중단 · 촬영 대기')
        self.canvas.itemconfigure(self.hint, text='' if ok else hint)
        label = f'수신 중   {self.size}' if ok else '카메라 대기'
        self.status.config(text=f'{label}     |     이번 실행에서 저장한 사진 {self.count}장')

    def capture(self):
        if not self.fresh() or self.frame is self.saved_frame:
            self.update_state()
            return
        try:
            path = save_photo(self.folder, self.robot, *self.frame)
        except OSError as exc:
            if self.auto:
                self.stop_auto('저장 실패')
            messagebox.showerror('사진 저장 실패', str(exc), parent=self.root)
            return
        self.saved_frame = self.frame
        self.count += 1
        if self.auto:
            self.taken += 1
            if self.taken >= self.limit:
                self.stop_auto('촬영 완료')
            else:
                self.next_shot = self.last + self.interval
        self.notice.config(text=f'저장 완료   {path.name}')
        print(path, flush=True)
        self.update_state()

    def tick(self):
        if not rclpy.ok():
            self.root.destroy()
            return
        rclpy.spin_once(self.node, timeout_sec=0)
        self.update_state()
        self.root.after(25, self.tick)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot', default='robot3', help='로봇 이름 (기본 robot3)')
    parser.add_argument('--output', type=Path, help='기본 저장 폴더 대신 사용할 경로')
    args = parser.parse_args()
    if not re.fullmatch('[A-Za-z_][A-Za-z_0-9]*', args.robot):
        parser.error('로봇 이름 예시: robot3')
    folder = args.output.expanduser().resolve() if args.output else BASE / args.robot / 'rgb'
    root = tk.Tk()
    rclpy.init(args=[])
    node = rclpy.create_node('turtlebot_rgb_camera', enable_rosout=False,
                             start_parameter_services=False)
    try:
        Camera(root, node, args.robot, folder)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
