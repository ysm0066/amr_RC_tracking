"""Read-only TurtleBot4 RGB detection viewer. No motion commands."""
import argparse
import time
from pathlib import Path
import cv2
import numpy as np
import torch
from ultralytics import YOLO

WEIGHTS = Path(__file__).resolve().parent/'yolo_training/car_chase_yolo/V2-1/weights/yolo26n_v2_1_A_best.pt'
TITLE = 'Robot3 | YOLO26n V2-1 A | Q / ESC to quit'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--weights', type=Path, default=WEIGHTS)
    parser.add_argument('--topic', default='/robot3/oakd/rgb/image_raw/compressed')
    parser.add_argument('--conf', type=float, default=0.25)
    parser.add_argument('--image', type=Path, help='Test a local photo without ROS or GUI')
    args = parser.parse_args()
    if not args.weights.is_file() or not 0 <= args.conf <= 1:
        parser.error(f'Check weights ({args.weights}) and confidence (0 to 1)')
    device = 0 if torch.cuda.is_available() else 'cpu'
    model = YOLO(str(args.weights))
    print(model.names, torch.cuda.get_device_name(0) if device == 0 else 'CPU', flush=True)

    def infer(frame):
        return model.predict(frame, imgsz=704, conf=args.conf, device=device, verbose=False)[0]

    if args.image:
        result = infer(str(args.image))
        print(result.verbose(), result.boxes.conf.tolist())
        return

    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage
    rclpy.init(args=[])
    node = rclpy.create_node('robot3_yolo_viewer', enable_rosout=False, start_parameter_services=False)
    waiting = np.zeros((704,704,3), np.uint8)
    cv2.putText(waiting,'Waiting for RGB frames...', (35,320),0,1,(0,200,255),2)
    cv2.putText(waiting,args.topic,(35,375),0,.65,(220,220,220),1)
    last = None
    view = waiting
    last_report = 0.0
    last_classes = None

    def receive(msg):
        nonlocal last, view, last_report, last_classes
        if not msg.data:
            return
        try:
            frame = cv2.imdecode(np.frombuffer(msg.data,np.uint8),cv2.IMREAD_COLOR)
        except cv2.error:
            return
        if frame is not None:
            result = infer(frame)
            view = result.plot()
            last = time.monotonic()
            classes = tuple(sorted(int(i) for i in result.boxes.cls.tolist()))
            if classes != last_classes or last - last_report >= 10:
                hits = [f'{model.names[int(i)]} {score:.2f}'
                        for i, score in zip(result.boxes.cls.tolist(), result.boxes.conf.tolist())]
                print(f'Live RGB {frame.shape[1]}x{frame.shape[0]} | ' +
                      (', '.join(hits) or 'no detections'), flush=True)
                last_report, last_classes = last, classes

    try:
        node.create_subscription(CompressedImage,args.topic,receive,
            QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        print('RGB:', args.topic, flush=True)
        cv2.namedWindow(TITLE,cv2.WINDOW_NORMAL)
        cv2.resizeWindow(TITLE,704,704)
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=0.03)
            cv2.imshow(TITLE,view if last is not None and time.monotonic()-last<2 else waiting)
            if cv2.waitKey(1)&255 in (27,ord('q'),ord('Q')) or cv2.getWindowProperty(TITLE,cv2.WND_PROP_VISIBLE)<1:
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
