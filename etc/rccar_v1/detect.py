"""01 · 압축 RGB 한 장 → YOLO 검출 → 클래스와 신뢰도 표시. 주행하지 않는다."""
from camera import CameraNode, SIZE, run


class YOLOImageSubscriber(CameraNode):
    window_size = (SIZE, SIZE)

    def __init__(self):
        super().__init__('rccar_detect_v1')

    def process_frame(self, image, header, depth, info):
        # 2_4_g처럼 프레임마다 독립적으로 검출한다. RCcar와 dummy를 모두 보여 준다.
        result = self.model.predict(source=image, imgsz=SIZE, rect=False,
                                    conf=self.confidence, verbose=False)[0]
        # plot()은 원본 좌표에 박스, 클래스명, 신뢰도를 그린다.
        # 두 번째 반환값은 이후 실습에서 ID별 위치를 넣을 자리다.
        return result.plot(), {}


def main():
    run(YOLOImageSubscriber)


if __name__ == '__main__':
    main()
