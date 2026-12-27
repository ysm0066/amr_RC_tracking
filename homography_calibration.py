"""고정 웹캠의 바닥 좌표를 SLAM 지도에 표시한다. ROS 주행 명령은 보내지 않는다.

turtlebot_map2에서는 웹캠 A, B, C, D 네 점으로 자동 보정한다.
다른 지도 또는 --manual 사용 시 웹캠과 지도에서 대응점을 직접 찍는다.
"""
import argparse
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import cv2
import numpy as np
from PIL import Image, ImageTk
import yaml


ROOT = Path(__file__).resolve().parent
DEFAULT_MAP = ROOT / 'maps' / 'turtlebot_map2.yaml'

# 180도 돌린 실측 사진 기준. A→B는 벽을 따라 벽 끝 O로 향하는 방향이다.
CORNER_NAMES = 'ABCD'
MAP_CORNERS_M = [
    [0.946, -1.285],  # A
    [1.546, -1.285],  # B
    [0.946, -1.885],  # C
    [1.546, -1.885],  # D
]


# 지도 YAML은 해상도와 원점을, PGM은 각 칸의 밝기를 제공한다. 두 파일을 한 쌍으로 읽는다.
def read_map(path):
    info = yaml.safe_load(path.read_text())
    image = cv2.imread(str(path.parent / info['image']), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise ValueError('지도 이미지를 읽지 못했습니다.')
    return info, image


# 예를 들어 해상도가 0.05 m이면 오른쪽 10칸은 회전 적용 전 +0.5 m다.
# 픽셀의 중심을 쓰므로 반 칸을 보정하고, pose @ grid로 격자 변환 뒤 지도 원점과 회전을 적용한다.
def pixel_to_map(info, height):
    # PGM 왼쪽 위 픽셀 중심을 (0, 0)으로 사용한다. ROS 원점은 왼쪽 아래 모서리다.
    x, y, yaw = info['origin']
    scale = info['resolution']
    c, s = np.cos(yaw), np.sin(yaw)
    pose = np.array([[c, -s, x], [s, c, y], [0, 0, 1]])
    grid = np.array([[scale, 0, scale / 2],
                     [0, -scale, (height - 0.5) * scale],
                     [0, 0, 1]])
    return pose @ grid


# 평면 변환 결과 (a, b, w)에서 실제 두 좌표는 (a/w, b/w)다. w가 0에 가까우면 오차가 크게 증폭된다.
def project(matrix, points):
    xy = np.asarray(points, dtype=float)
    uvw = xy @ matrix[:, :2].T + matrix[:, 2]
    if not np.isfinite(uvw).all() or np.any(np.abs(uvw[..., 2]) < 1e-9):
        raise ValueError('이 위치는 변환할 수 없습니다.')
    return uvw[..., :2] / uvw[..., 2:]


# 같은 바닥점을 두 화면에서 같은 순서로 짝짓는다. 한 쌍이 두 식을 주므로 자유도 8인 변환에 최소 네 쌍이 필요하다.
def fit_points(camera_points, map_points):
    if len(camera_points) != len(map_points) or len(camera_points) < 4:
        raise ValueError('기준점 쌍을 4개 이상 완성하세요.')
    src, dst = [np.asarray(p, dtype=float) for p in (camera_points, map_points)]
    for points in (src, dst):
        if len(np.unique(points, axis=0)) != len(points):
            raise ValueError('중복된 기준점을 수정하세요.')
    matrix, _ = cv2.findHomography(src, dst)
    if matrix is None or not np.isfinite(matrix).all() or np.linalg.matrix_rank(matrix) < 3:
        raise ValueError('기준점을 일직선이 되지 않게 넓게 배치하세요.')
    depth = src @ matrix[2, :2] + matrix[2, 2]
    if depth.min() <= 0 <= depth.max():
        raise ValueError('기준점 순서와 위치를 확인하세요.')
    errors = np.linalg.norm(project(matrix, src) - dst, axis=1)
    return matrix, errors


# 이 아래는 보정 도구의 화면과 입력 처리다. 통합 주행에서는 저장된 결과와 위의 변환 함수만 사용한다.
# 실행 순서 · main → mouse_callback에서 대응점 선택 → apply로 변환 계산 → save로 보정값 저장
class Calibration:
    def __init__(self, window, camera, frame, path, device, manual=False):
        self.window = window
        self.camera = camera
        self.frame = frame
        self.path = path
        self.device = device
        self.info, self.image = read_map(path)
        self.world = pixel_to_map(self.info, len(self.image))
        self.camera_points = []
        self.fixed = not manual and path.resolve() == DEFAULT_MAP.resolve()
        self.map_points = []
        if self.fixed:
            # 기존 변환 및 YAML 형식에 맞게 map(m) → 원본 PGM 픽셀로 역변환한다.
            self.map_points = project(np.linalg.inv(self.world), MAP_CORNERS_M).tolist()
        self.matrix = None
        self.probe = None
        self.paused = False

        window.title('웹캠 · SLAM 기준점 설정')
        window.geometry(f'{min(1280, window.winfo_screenwidth()-50)}x'
                        f'{min(900, window.winfo_screenheight()-110)}')
        window.minsize(820, 540)
        panel = ttk.Frame(window, padding=12)
        panel.pack(fill='both', expand=True)
        panel.columnconfigure(0, weight=7, uniform='view')
        panel.columnconfigure(1, weight=3, uniform='view')
        panel.rowconfigure(1, weight=1)
        self.views = []
        mode = 'A → B → C → D 자동 보정' if self.fixed else '수동 대응점'
        for i, title in enumerate((f'웹캠 {device}   ·   {mode}', f'SLAM   ·   {path.name}')):
            ttk.Label(panel, text=title, font=('Sans', 12, 'bold')).grid(
                row=0, column=i, sticky='w', pady=6)
            view = tk.Canvas(panel, bg='#182330', width=1, height=1, highlightthickness=0)
            view.grid(row=1, column=i, sticky='nsew', padx=2)
            view.bind('<Button-1>', lambda e, side=i: self.mouse_callback(e, side))
            view.bind('<Configure>', lambda e, side=i: self.draw(side))
            self.views.append(view)

        self.status = tk.StringVar()
        self.result = tk.StringVar()
        ttk.Label(panel, textvariable=self.status, font=('Sans', 11, 'bold')).grid(
            row=2, column=0, columnspan=2, sticky='w', pady=5)
        ttk.Label(panel, textvariable=self.result).grid(
            row=3, column=0, columnspan=2, sticky='w')
        bar = ttk.Frame(panel)
        bar.grid(row=4, column=0, columnspan=2, sticky='w', pady=8)
        self.freeze = ttk.Button(bar, text='화면 정지', command=self.toggle)
        self.freeze.pack(side='left')
        actions = [('한 점 취소', self.undo), ('초기화', self.reset)]
        if not self.fixed:
            actions.extend([('호모그래피 적용', self.apply), ('기준점 편집', self.edit)])
        actions.extend([('YAML 저장', self.save), ('종료', window.destroy)])
        for title, action in actions:
            ttk.Button(bar, text=title, command=action).pack(side='left', padx=3)
        self.edit()
        self.window.after(40, self.update_frame)

    def toggle(self):
        self.paused = not self.paused
        self.freeze.config(text='실시간 재개' if self.paused else '화면 정지')

    def update_frame(self):
        if not self.paused:
            ok, frame = self.camera.read()
            if not ok or frame.shape != self.frame.shape:
                self.toggle()
                self.status.set('영상 수신 실패 또는 해상도 변경 · 마지막 화면을 표시합니다.')
            else:
                self.frame = frame
                self.draw(0)
        self.window.after(40, self.update_frame)

    def draw(self, side):
        view = self.views[side]
        image = self.image if side else cv2.cvtColor(self.frame, cv2.COLOR_BGR2RGB)
        h, w = image.shape[:2]
        width, height = view.winfo_width(), view.winfo_height()
        scale = min(width / w, height / h)
        dw, dh = max(1, round(w * scale)), max(1, round(h * scale))
        left, top = (width - dw) // 2, (height - dh) // 2
        view.box = (left, top, dw, dh, w, h)
        resized = cv2.resize(image, (dw, dh), interpolation=(
            cv2.INTER_NEAREST if side else cv2.INTER_LINEAR))
        view.photo = ImageTk.PhotoImage(Image.fromarray(resized))
        view.delete('all')
        view.create_image(left, top, anchor='nw', image=view.photo)
        points = self.map_points if side else self.camera_points
        if self.fixed and len(points) == 4:
            # 클릭 순서와 달리 사각형의 둘레는 A-B-D-C 순서다.
            outline = [(left + (points[i][0] + 0.5) * dw / w,
                        top + (points[i][1] + 0.5) * dh / h) for i in (0, 1, 3, 2)]
            view.create_polygon(outline, fill='', outline='#ff8c24', width=2)
        for i, (u, v) in enumerate(points + ([self.probe[side]] if self.probe else [])):
            x = left + (u + 0.5) * dw / w
            y = top + (v + 0.5) * dh / h
            test = i == len(points)
            color = '#ff3030' if test else '#00d5ef'
            if self.fixed and not test and i == len(self.camera_points):
                color = '#ffcc33'
            view.create_oval(x-6, y-6, x+6, y+6, outline='black', fill=color)
            if not test:
                label = CORNER_NAMES[i] if self.fixed else str(i+1)
                view.create_text(x, y, text=label, font=('Sans', 8, 'bold'))

    # 클릭 순서가 곧 대응점의 순서다. 한쪽만 순서를 바꾸면 엉뚱한 두 지점이 짝지어진다.
    def mouse_callback(self, event, side):
        if self.fixed and side:
            return
        left, top, dw, dh, w, h = self.views[side].box
        x, y = event.x - left, event.y - top
        if not (0 <= x < dw and 0 <= y < dh):
            return
        point = ((x + 0.5) * w / dw - 0.5, (y + 0.5) * h / dh - 0.5)
        if self.matrix is not None:
            if not side:
                self.check_point(point)
        elif self.fixed:
            self.camera_points.append(point)
            if len(self.camera_points) == 4:
                self.apply()
            else:
                self.edit()
        elif side == int(len(self.camera_points) > len(self.map_points)):
            (self.map_points if side else self.camera_points).append(point)
            self.edit()

    # 새 점으로 보정 결과를 검사한다. 기준점이 잘 맞아도 그 사이의 다른 위치에서 오차가 날 수 있다.
    def check_point(self, point):
        self.probe = None
        try:
            u, v = project(self.matrix, point)
            h, w = self.image.shape
            if not (-0.5 <= u < w-0.5 and -0.5 <= v < h-0.5):
                raise ValueError('변환 위치가 지도 밖입니다.')
            self.probe = (point, (u, v))
            x, y = project(self.world, (u, v))
            hull = cv2.convexHull(np.float32(self.camera_points))
            warning = '  ·  기준점 영역 밖 (외삽)' if cv2.pointPolygonTest(hull, point, False) < 0 else ''
            self.result.set(f'지도 픽셀 ({u:.2f}, {v:.2f})   ·   map X {x:.3f} m   Y {y:.3f} m{warning}')
        except ValueError as error:
            self.result.set(str(error))
        self.draw(0)
        self.draw(1)

    def edit(self):
        self.matrix = self.probe = None
        if self.fixed:
            n = len(self.camera_points)
            hints = ('벽 쪽 두 점 중 벽 끝 O에서 먼 쪽', '벽 쪽의 나머지 모서리',
                     'A에서 벽 반대쪽으로 마주 보는 모서리', '마지막 모서리 · 클릭하면 자동 적용')
            self.status.set(f'웹캠 {n+1}/4   ·   {CORNER_NAMES[n]}   {hints[n]}')
            self.result.set('테이프 바깥 모서리만 클릭하세요. 오른쪽 지도에서 다음 기준점이 노란색으로 표시됩니다.')
        else:
            n = len(self.map_points)
            target = '오른쪽 지도에서 같은 위치' if len(self.camera_points) > n else '왼쪽 웹캠에서 바닥 지점'
            self.status.set(f'{n}쌍 완료   ·   {n+1}번   {target}을 클릭하세요.')
            self.result.set('넓게 분산된 4쌍 이상을 지정한 뒤 호모그래피 적용을 누르세요. 6~10쌍 권장')
        self.draw(0)
        self.draw(1)

    def undo(self):
        points = self.camera_points if self.fixed or len(self.camera_points) > len(self.map_points) else self.map_points
        if points:
            points.pop()
        self.edit()

    def reset(self):
        self.camera_points.clear()
        if not self.fixed:
            self.map_points.clear()
        self.edit()

    # 수동 대응점 또는 미리 정한 모서리 정보를 사용해 웹캠에서 지도까지의 변환을 계산한다.
    def apply(self):
        try:
            if self.fixed:
                boundary = np.float32(self.camera_points)[[0, 1, 3, 2]]
                if not cv2.isContourConvex(boundary) or cv2.contourArea(boundary, oriented=True) <= 0:
                    raise ValueError('모서리 순서를 확인하세요. A → B → C → D 순서이며 C는 A 맞은편입니다.')
            self.matrix, errors = fit_points(self.camera_points, self.map_points)
        except (ValueError, cv2.error) as error:
            if self.fixed:
                self.undo()
            self.result.set(str(error))
            return
        if self.fixed:
            self.status.set('A · B · C · D 자동 적용 완료   ·   웹캠에서 다른 바닥 지점을 클릭해 확인하세요.')
            self.result.set('사각형 중심 예상값   X 1.246 m   Y -1.585 m   ·   확인 후 YAML 저장')
            self.draw(0)
            self.draw(1)
            return
        cm = errors * self.info['resolution'] * 100
        self.status.set(f'{len(cm)}쌍 적용   ·   기준점 평균 오차 {cm.mean():.1f} cm'
                        f'   ·   최대 {cm.max():.1f} cm ({cm.argmax()+1}번)')
        self.result.set('웹캠에서 기준점으로 쓰지 않은 바닥 위치를 클릭해 빨간 점을 확인하세요.')

    # 다음 주행에서 다시 클릭하지 않아도 되도록 대응점, 카메라 설정과 변환 행렬을 함께 저장한다.
    def save(self):
        if self.matrix is None:
            self.result.set('먼저 A, B, C, D를 클릭하세요.' if self.fixed else '먼저 호모그래피를 적용하세요.')
            return
        path = filedialog.asksaveasfilename(
            initialdir=self.path.parent, initialfile=self.path.stem + '_homography.yaml',
            defaultextension='.yaml', filetypes=[('YAML', '*.yaml')])
        if not path:
            return
        if Path(path).resolve() in (self.path.resolve(), (self.path.parent / self.info['image']).resolve()):
            messagebox.showerror('저장 실패', '원본 지도와 다른 파일명을 선택하세요.')
            return
        data = dict(map_yaml=str(self.path.resolve()), map_info=self.info,
                    camera_index=self.device, camera_size=list(self.frame.shape[1::-1]),
                    map_size=list(self.image.shape[::-1]), camera_points=self.camera_points,
                    map_pixels=self.map_points, camera_to_pixel=self.matrix.tolist(),
                    camera_to_map_m=(self.world @ self.matrix).tolist())
        if self.fixed:
            data.update(corner_order=list(CORNER_NAMES), map_points_m=MAP_CORNERS_M)
        try:
            Path(path).write_text(yaml.safe_dump(data, sort_keys=False))
            self.result.set(f'저장 완료   {path}')
        except OSError as error:
            messagebox.showerror('저장 실패', str(error))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', type=int, default=2)
    parser.add_argument('--map', type=Path, default=DEFAULT_MAP)
    parser.add_argument('--manual', action='store_true', help='웹캠과 지도에서 대응점을 직접 지정')
    args = parser.parse_args()
    camera = cv2.VideoCapture(args.camera)
    try:
        ok, frame = camera.read()
        if not ok:
            parser.error('웹캠을 열 수 없습니다. --camera 번호와 다른 앱의 사용 여부를 확인하세요.')
        window = tk.Tk()
        Calibration(window, camera, frame, args.map, args.camera, manual=args.manual)
        window.mainloop()
    finally:
        camera.release()


if __name__ == '__main__':
    main()
