"""02 · 연속 RGB 영상 → 객체별 추적 ID 표시. 주행하지 않는다."""
from camera import CameraNode, SIZE, run


def track_objects(model, image, confidence, classes=None):
    # 2_4_i의 persist=True로 이전 프레임의 추적 정보를 다음 프레임에 연결한다.
    # 클래스 번호(차종)와 추적 ID(각 차량)는 다르다. 가려지면 ID가 바뀔 수 있다.
    return model.track(source=image, persist=True, tracker='bytetrack.yaml',
                       imgsz=SIZE, rect=False, conf=confidence, classes=classes,
                       verbose=False)[0]


class YOLOTracker(CameraNode):
    window_size = (SIZE, SIZE)

    def __init__(self):
        super().__init__('rccar_track_v1')

    def process_frame(self, image, header, depth, info):
        result = track_objects(self.model, image, self.confidence)
        # 추적기가 ID를 확정한 박스에만 id:번호가 표시된다.
        return result.plot(), {}


def main():
    run(YOLOTracker)


if __name__ == '__main__':
    main()
