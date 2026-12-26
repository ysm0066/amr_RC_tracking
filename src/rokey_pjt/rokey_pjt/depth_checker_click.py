"""Report the depth of a clicked pixel on the displayed stereo frame."""

import cv2
import numpy as np
import rclpy

from rokey_pjt.depth_checker import DepthChecker

WINDOW_NAME = 'Depth Image (Click to get distance)'


class ClickDepthChecker(DepthChecker):
    """Keep the metric depth frame paired with the displayed colour map."""

    def __init__(self):
        super().__init__('depth_checker_click')
        self.depth_m = None
        self.clicked = None

    def annotate(self, view, depth, u, v):
        """Retain the measurement until the next click."""
        if self.depth_m is not None and self.depth_m.shape != depth.shape:
            self.clicked = None
        self.depth_m = depth
        if self.clicked:
            x, y, label = self.clicked
            cv2.circle(view, (x, y), 6, (255, 255, 255), 2)
            cv2.putText(view, label, (12, 32), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (255, 255, 255), 2)

    def mouse_callback(self, event, x, y, flags, param):
        """Log the sampled Z depth in metres on left click."""
        if event != cv2.EVENT_LBUTTONDOWN or self.depth_m is None:
            return
        height, width = self.depth_m.shape
        if not (0 <= x < width and 0 <= y < height):
            return
        z = self.depth_m[y, x]
        value = f'{z:.2f} m' if np.isfinite(z) and z > 0 else 'N/A'
        label = f'Clicked ({x}, {y}) | Z = {value}'
        self.clicked = (x, y, label)
        self.get_logger().info(label)


def main(args=None):
    """Run the interactive viewer on the PC."""
    rclpy.init(args=args)
    node = ClickDepthChecker()
    try:
        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(WINDOW_NAME, node.mouse_callback)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.view is not None:
                cv2.imshow(WINDOW_NAME, node.view)
            if cv2.waitKey(1) & 0xFF in (ord('q'), ord('Q'), 27):
                break
            if cv2.getWindowProperty(WINDOW_NAME, cv2.WND_PROP_VISIBLE) < 1:
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
