"""RGB/Depth 박스 측정. 기본은 연습, --live는 robot3의 압축 영상만 구독합니다.

단색 무광 박스의 앞면을 정면으로 촬영하세요. RGB에서 앞면 중앙을 클릭하고
두 사각형을 확인한 뒤 측정하세요. 기존 슬라이더 보정값은 읽거나 적용하지 않습니다.
"""
import argparse
import csv
from datetime import datetime
from pathlib import Path
import time
import tkinter as tk
from tkinter import messagebox, ttk

import cv2
import numpy as np
from PIL import Image, ImageTk

from camera_alignment import RGB, DEPTH, decode

TARGET = 100
FOLDER = Path(__file__).resolve().parent / 'measurement_results'
METRICS = ('dx_px', 'dy_px', 'center_error_px', 'left_px', 'right_px', 'top_px',
           'bottom_px', 'width_diff_px', 'height_diff_px', 'z_mm', 'gap_ms')
LABELS = ('X 차이', 'Y 차이', '중심 거리', '왼쪽', '오른쪽', '위쪽', '아래쪽',
          '폭 차이', '높이 차이', '깊이 mm', '시간차 ms')
FIELDS = ('left', 'top', 'right', 'bottom', 'cx', 'cy', 'width', 'height')


def demo(index):
    # 알려진 오차를 가진 정면 박스. 10번째마다 깊이 결측을 모사한다.
    rgb = np.full((480, 640, 3), (82, 53, 32), np.uint8)
    z = np.full((480, 640), 2450, np.uint16)
    rgb[140:340, 190:450] = (118, 179, 231)
    z[145:345, 198:458] = 0 if index % 10 == 0 else 1000
    return rgb, z


def rectangle(mask, point):
    """중앙 60%의 가로·세로 스캔선에서 경계 중앙값을 구한다."""
    x, y = point
    mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    _, ids, stats, _ = cv2.connectedComponentsWithStats(mask)
    label = ids[y, x]
    if label == 0:
        return None, '선택점에 유효한 면이 없습니다'
    l, t, w, h, area = map(int, stats[label])
    if l == 0 or t == 0 or l+w >= mask.shape[1] or t+h >= mask.shape[0]:
        return None, '배경과 연결되거나 화면에 잘림'
    if min(w, h) < 30 or area < .70*w*h:
        return None, '작거나 사각형이 아닌 영역'
    obj = ids[t:t+h, l:l+w] == label

    def sides(rows, start):
        middle = rows[len(rows)//5:len(rows)*4//5]
        middle = middle[middle.any(axis=1)]
        a = middle.argmax(axis=1)
        b = rows.shape[1]-1-middle[:, ::-1].argmax(axis=1)
        if max(np.percentile(edge, 90)-np.percentile(edge, 10) for edge in (a, b)) > max(6, .12*rows.shape[1]):
            raise ValueError('변이 불규칙합니다')
        return float(start+np.median(a)), float(start+np.median(b))

    try:
        left, right = sides(obj, l)
        top, bottom = sides(obj.T, t)
    except ValueError as exc:
        return None, str(exc)
    if not (left < x < right and top < y < bottom):
        return None, '앞면 중앙을 선택하세요'
    return dict(zip(FIELDS, (left, top, right, bottom, (left+right)/2,
                              (top+bottom)/2, right-left+1, bottom-top+1))), ''


def detect(rgb, z, point, color_tol, depth_tol):
    """동일한 내부 지점을 시작점으로 서로 독립적으로 두 면을 검출한다."""
    x, y = point
    patch = np.s_[max(0,y-5):y+6, max(0,x-5):x+6]
    lab = cv2.cvtColor(cv2.GaussianBlur(rgb, (3, 3), 0), cv2.COLOR_BGR2LAB)
    ref = np.median(lab[patch].reshape(-1, 3), axis=0).astype(np.uint8)
    diff = cv2.absdiff(lab, tuple(map(int, ref)) + (0,)).astype(np.int32)
    a, err_a = rectangle(np.sum(diff*diff, axis=2) <= color_tol**2, point)
    valid = z[patch][z[patch] > 0]
    b = None
    err_b = '유효한 깊이 부족'
    row = {}
    if valid.size >= z[patch].size*.6:
        distance = float(np.median(valid))
        row['z_mm'] = distance
        mask = (z > 0) & (np.abs(z.astype(np.int32)-distance) <= depth_tol)
        b, err_b = rectangle(mask, point)
    for name, box in [('rgb', a), ('depth', b)]:
        if box:
            row.update({f'{name}_{key}': v for key, v in box.items()})
    errors = [f'{name} {err}' for name, err in [('RGB', err_a), ('Depth', err_b)] if err]
    if a and b:
        if any(abs(a[k]/b[k]-1) > .25 for k in ('width', 'height')):
            errors.append('검출 크기 차이 25% 초과')
        else:
            dx, dy = a['cx']-b['cx'], a['cy']-b['cy']
            row.update(dx_px=dx, dy_px=dy, center_error_px=float(np.hypot(dx, dy)))
            for k in ('left','right','top','bottom','width','height'):
                row[k+('_diff_px' if k in ('width','height') else '_px')] = a[k]-b[k]
    row.update(valid=int(not errors), reason=' / '.join(errors))
    return a, b, row


def summary(rows):
    valid = [r for r in rows if r['valid']]
    if not valid:
        return {}
    vals = np.array([[r[k] for k in METRICS] for r in valid])
    return dict(zip(METRICS, zip(vals.mean(axis=0), np.median(vals, axis=0),
                                  vals.std(axis=0))))


def save_csv(rows, folder=FOLDER):
    """한 번의 측정에 대한 요약 및 실패를 포함한 프레임별 데이터를 한 표에 저장."""
    if not rows:
        raise ValueError('측정 결과가 없습니다')
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / (rows[0]['mode'] + datetime.now().strftime('_%Y%m%d_%H%M%S_%f.csv'))
    keys = list(dict.fromkeys(k for row in rows for k in row))
    totals = dict(total=len(rows), accepted=sum(r['valid'] for r in rows))
    totals['success_pct'] = round(100*totals['accepted']/len(rows), 2)
    stats = summary(rows)
    with path.open('x', encoding='utf-8-sig', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=['record', *totals, *keys])
        writer.writeheader()
        for i, kind in enumerate(('mean', 'median', 'std_population')):
            writer.writerow(dict(record=kind, **totals, **{k: round(v[i], 5) for k,v in stats.items()}))
        for row in rows:
            writer.writerow(dict(record='pair', **row))
    return path


def stamp(msg):
    return msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec


class Measure:
    def __init__(self, root, live):
        self.root, self.live = root, live
        self.point = self.pair = self.result = None
        self.rows, self.photos = [], []
        self.active = self.saved = False
        self.gap = self.last = self.index = self.bad = 0
        self.stamps = (0, 0)
        self.counts = [0, 0]
        self.error = ''
        self.view = min(512, (root.winfo_screenwidth()-70)//2,
                        400 if root.winfo_screenheight() < 800 else 512)
        self.height = self.view*3//4
        root.title('RGB · Depth  |  공간 정렬 측정')
        root.resizable(False, False)
        root.protocol('WM_DELETE_WINDOW', self.close)
        body = ttk.Frame(root, padding=10)
        body.pack()
        self.status = ttk.Label(body, font=('Sans', 11, 'bold'))
        self.status.pack(anchor='w')
        views = ttk.Frame(body)
        views.pack(pady=4)
        self.views = []
        for i, title in enumerate(('RGB     |     박스 앞면 중앙 클릭', 'Depth     |     검은색은 깊이 결측')):
            panel = ttk.Frame(views)
            panel.pack(side='left', padx=3)
            ttk.Label(panel, text=title).pack(anchor='w')
            canvas = tk.Canvas(panel, width=self.view, height=self.height, bg='#142131',
                               highlightthickness=0, cursor='crosshair' if not i else 'arrow')
            canvas.pack()
            canvas.create_image(0, 0, anchor='nw')
            self.views.append(canvas)
        self.views[0].bind('<Button-1>', self.choose)
        self.info = ttk.Label(body, foreground='#00567b', wraplength=2*self.view)
        self.info.pack(anchor='w')
        settings = ttk.Frame(body)
        settings.pack(fill='x', pady=5)
        self.entries = []
        for text, default in [('실측 거리 (m)', '' if live else '1.0'), ('RGB 색 허용폭', '32'),
                              ('깊이 허용폭 (±mm)', '100')]:
            ttk.Label(settings, text=text).pack(side='left')
            entry = ttk.Entry(settings, width=7)
            entry.insert(0, default)
            entry.pack(side='left', padx=(4,14))
            entry.bind('<Return>', self.recheck)
            self.entries.append(entry)
        self.check = ttk.Button(settings, text='다시 검출', command=self.recheck)
        self.check.pack(side='left')
        controls = ttk.Frame(body)
        controls.pack(fill='x')
        self.buttons = []
        for name, fn in [('측정 시작', self.start), ('측정 중단', self.stop),
                         ('CSV 저장…', self.export), ('초기화', self.reset)]:
            btn = ttk.Button(controls, text=name, command=fn)
            btn.pack(side='left', padx=(0,5))
            self.buttons.append(btn)
        self.bar = ttk.Progressbar(controls, maximum=TARGET)
        self.bar.pack(side='left', expand=True, fill='x', padx=6)
        self.progress = ttk.Label(body, font=('Sans',10,'bold'))
        self.progress.pack(anchor='w', pady=4)
        self.table = ttk.Treeview(body, columns=METRICS[:7], show='headings', height=3)
        # 첫 열은 통계명, 나머지는 핵심 지표. 네 변의 개별 오차는 CSV에도 기록한다.
        self.table.configure(columns=('stat', *METRICS[:7]))
        for key, name in zip(('stat', *METRICS[:7]), ('픽셀', *LABELS[:7])):
            self.table.heading(key, text=name)
            self.table.column(key, width=self.view//4, anchor='center', stretch=False)
        for j in range(3):
            self.table.insert('', 'end', iid=str(j))
        self.table.pack()
        self.footer = ttk.Label(body)
        self.footer.pack(anchor='w', pady=(4,0))
        self.stats()
        if live:
            self.connect()
        self.tick()

    def connect(self):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage
        from message_filters import Subscriber, ApproximateTimeSynchronizer
        self.ros = rclpy
        self.node = rclpy.create_node('auto_alignment_measure', enable_rosout=False,
                                      start_parameter_services=False)
        self.inputs = [Subscriber(self.node, CompressedImage, t, qos_profile=qos_profile_sensor_data)
                       for t in (RGB, DEPTH)]
        for i, stream in enumerate(self.inputs):
            stream.registerCallback(self.track, i)
        self.sync = ApproximateTimeSynchronizer(self.inputs, queue_size=300, slop=.06)
        self.sync.registerCallback(self.receive)

    def track(self, msg, i):
        self.counts[i] += 1

    def receive(self, rgb, depth):
        if self.rows and not self.active:
            return
        times = (stamp(rgb), stamp(depth))
        if min(times) <= 0 or abs(times[0]-times[1]) >= 60_000_000:
            return
        try:
            pair = decode(rgb, depth)
        except (ValueError, cv2.error):
            self.bad += 1
            self.error = '디코딩 실패'
            return
        self.frame(pair, times)

    def params(self):
        try:
            c, d = (int(e.get()) for e in self.entries[1:])
            if 1 <= c <= 200 and 5 <= d <= 1000:
                return c, d
        except ValueError:
            pass
        raise ValueError('RGB 허용폭은 1~200, 깊이 허용폭은 5~1000 정수로 입력하세요.')

    def choose(self, event):
        if self.pair is None or self.active or self.rows:
            return
        self.point = (min(639, max(0, int(event.x*640/self.view))),
                      min(479, max(0, int(event.y*480/self.height))))
        self.recheck()

    def recheck(self, event=None):
        if not self.active and not self.rows and self.pair is not None:
            self.render()

    def frame(self, pair, times):
        self.pair, self.stamps = pair, times
        self.gap = abs(times[0]-times[1])/1e6
        self.last = time.monotonic()
        self.error = ''
        self.render()
        if self.active and times[0] not in self.seen[0] and times[1] not in self.seen[1]:
            for used, t in zip(self.seen, times):
                used.add(t)
            record = dict(mode='robot3' if self.live else 'demo', index=len(self.rows)+1,
                          distance_m=self.distance, seed_x=self.point[0], seed_y=self.point[1],
                          color_tol=self.tol[0], depth_tol_mm=self.tol[1],
                          rgb_ns=times[0], depth_ns=times[1], gap_ms=self.gap, **self.result)
            self.rows.append(record)
            self.stats()
            if len(self.rows) >= TARGET:
                self.stop()

    def render(self):
        color, z = self.pair
        a = b = self.result = None
        if self.point:
            try:
                settings = self.tol if self.active else self.params()
                a,b,self.result = detect(color, z, self.point, *settings)
            except ValueError as exc:
                self.info.config(text=str(exc))
            else:
                if self.result['valid']:
                    self.info.config(text=f"현재 RGB − Depth    X {self.result['dx_px']:+.1f} px    "
                        f"Y {self.result['dy_px']:+.1f} px    깊이 {self.result['z_mm']:.0f} mm    "
                        "두 테두리가 같은 앞면을 감싸는지 확인하세요.")
                else:
                    self.info.config(text='검출 제외  ·  '+self.result['reason'])
        else:
            self.info.config(text='왼쪽 영상에서 단색 박스 앞면의 중앙을 클릭하세요.  두 영상에 모두 보이는 지점을 선택하세요.')
        depth_img = cv2.applyColorMap(np.minimum(z//16,255).astype(np.uint8), cv2.COLORMAP_TURBO)
        depth_img[z==0] = 0
        photos = []
        for i,(img,box,ink) in enumerate(((color.copy(),a,(0,170,255)),(depth_img,b,(255,245,0)))):
            if box:
                l,t,r,bot,cx,cy = (round(box[k]) for k in FIELDS[:6])
                for col, line in [((15,15,15),5),(ink,2)]:
                    cv2.rectangle(img,(l,t),(r,bot),col,line)
                    cv2.drawMarker(img,(cx,cy),col,cv2.MARKER_CROSS,20,line)
                cv2.putText(img,f"({box['cx']:.1f}, {box['cy']:.1f})",(l,max(20,t-8)),
                            cv2.FONT_HERSHEY_SIMPLEX,.55,ink,2)
            if self.point:
                cv2.circle(img,self.point,6,(255,255,255),2)
            scaled = cv2.resize(img,(self.view,self.height),interpolation=cv2.INTER_AREA)
            photos.append(ImageTk.PhotoImage(Image.fromarray(cv2.cvtColor(scaled,cv2.COLOR_BGR2RGB))))
            self.views[i].itemconfigure(1,image=photos[-1])
        self.photos = photos

    def stats(self):
        n = len(self.rows)
        good = sum(r['valid'] for r in self.rows)
        self.bar.configure(value=n)
        self.progress.config(text=f'{n} / {TARGET}쌍     유효 {good}    제외 {n-good}    ' +
                             (f'검출 성공률 {100*good/n:.1f}%' if n else '측정 전'))
        data = summary(self.rows)
        for j,name in enumerate(('평균','중앙값','표준편차')):
            self.table.item(str(j),values=[name]+[f'{data[k][j]:.2f}' if data else '—' for k in METRICS[:7]])
        note = (f"평균 시각 차이 {data['gap_ms'][0]:.1f} ms   ·   깊이 중앙값 {data['z_mm'][1]:.0f} mm"
                if data else '유효한 쌍만 통계에 반영합니다.')
        self.footer.config(text=note+'    |    좌표 차이 = RGB − Depth    ·    자동 보정 없음')

    def start(self):
        if self.rows or self.active or not self.point or not self.pair:
            return
        try:
            self.tol = self.params()
            self.distance = float(self.entries[0].get())
            if not np.isfinite(self.distance) or self.distance <= 0:
                raise ValueError()
        except ValueError:
            messagebox.showwarning('입력 확인','양수인 실측 거리(m), 색 허용폭 1~200, 깊이 허용폭 5~1000을 입력하세요.')
            return
        self.recheck()
        if not self.result or not self.result['valid'] or time.monotonic()-self.last > 2:
            messagebox.showwarning('검출 확인','최근 영상에서 두 테두리를 모두 확인한 다음 시작하세요.')
            return
        self.seen = ({self.stamps[0]}, {self.stamps[1]})
        self.active = True
        self.controls()

    def stop(self):
        self.active = False
        self.controls()

    def controls(self):
        locked = self.active or bool(self.rows)
        for w in [*self.entries, self.check]:
            w.configure(state='disabled' if locked else 'normal')
        for btn, enabled in zip(self.buttons,(not locked and self.point is not None, self.active,
                                bool(self.rows) and not self.active, not self.active)):
            btn.configure(state='normal' if enabled else 'disabled')

    def discard(self):
        return not self.rows or self.saved or messagebox.askyesno('결과 확인','저장하지 않은 측정 결과를 버릴까요?')

    def reset(self):
        if self.active or not self.discard():
            return
        self.rows.clear()
        self.saved = False
        self.point = self.result = self.pair = None
        for c in self.views:
            c.itemconfigure(1,image='')
        self.info.config(text='새 영상 대기 중')
        self.last = 0
        self.stats()
        self.controls()

    def export(self):
        if self.active or not self.rows:
            return
        mode = '실제 측정' if self.live else '합성 연습'
        if not messagebox.askyesno('CSV 저장',f'{mode} {len(self.rows)}쌍을 다음 폴더에 저장할까요?\n{FOLDER}\n영상은 저장하지 않습니다.'):
            return
        try:
            path = save_csv(self.rows)
        except OSError as exc:
            messagebox.showerror('파일 저장 실패',str(exc))
            return
        self.saved = True
        messagebox.showinfo('저장 완료',str(path))

    def close(self):
        if self.discard():
            self.root.destroy()

    def tick(self):
        if self.live:
            for _ in range(4):
                self.ros.spin_once(self.node,timeout_sec=0)
        elif self.active or not self.rows:
            self.index += 1
            t = self.index*100_000_000
            self.frame(demo(self.index if self.active else 1),(t,t+4_000_000))
        status = (f'robot3    RGB {self.counts[0]}    Depth {self.counts[1]}    디코딩 실패 {self.bad}'
                  if self.live else '연습 영상    예상 X −8 px, Y −5 px, 검출 90%')
        if self.rows and not self.active:
            state = '완료' if len(self.rows) == TARGET else '중단'
            status += f'    |    {state} · 마지막 화면 고정'
        elif time.monotonic()-self.last > 2:
            status += '    |    '+(self.error or '수신 대기 · 시각 차이 60ms 미만 필요')
        else:
            status += '    |    '+('측정 중' if self.active else '미리보기')+f'    {self.gap:.1f} ms'
        self.status.config(text=status)
        self.controls()
        self.root.after(25 if self.live else 100,self.tick)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--live',action='store_true',help='robot3 카메라 실시간 측정')
    args = parser.parse_args()
    root = tk.Tk()
    if args.live:
        import rclpy
        rclpy.init(args=[])
    try:
        app = Measure(root, args.live)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if args.live:
            if 'app' in locals() and hasattr(app,'node'):
                app.node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
