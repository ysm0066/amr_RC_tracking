"""Display depth at the principal point of the stereo camera."""

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

DEPTH_TOPIC = '/robot3/oakd/stereo/image_raw'
CAMERA_INFO_TOPIC = '/robot3/oakd/stereo/camera_info'
NORMALIZE_DEPTH_RANGE = 3.0
WINDOW = 'Depth Image with Center Mark'


def depth_in_meters(image, encoding):
    """Convert standard ROS depth encodings to metres."""
    if encoding == '16UC1':
        return image.astype(np.float32) / 1000.0
    if encoding == '32FC1':
        return image
    raise ValueError(f'Unsupported depth encoding: {encoding}')


class DepthChecker(Node):
    """Subscribe to depth and calibration data without controlling the robot."""

    def __init__(self, node_name='depth_checker'):
        super().__init__(node_name)
        self.bridge = CvBridge()
        self.K = None
        self.size = None
        self.view = None
        self.subscription = self.create_subscription(
            Image, DEPTH_TOPIC, self.depth_callback, qos_profile_sensor_data)
        self.camera_info_subscription = self.create_subscription(
            CameraInfo, CAMERA_INFO_TOPIC, self.camera_info_callback, qos_profile_sensor_data)
        self.get_logger().info(f'Waiting for {DEPTH_TOPIC} and {CAMERA_INFO_TOPIC}')

    def camera_info_callback(self, msg):
        """Update camera intrinsics when the calibration changes."""
        matrix = np.array(msg.k).reshape(3, 3)
        if not np.isfinite(matrix).all() or matrix[0, 0] <= 0 or matrix[1, 1] <= 0:
            self.K = None
            self.get_logger().warning('Invalid CameraInfo', throttle_duration_sec=3.0)
            return
        if not np.array_equal(self.K, matrix):
            self.get_logger().info(
                f'fx={matrix[0, 0]:.2f}, fy={matrix[1, 1]:.2f}, '
                f'cx={matrix[0, 2]:.2f}, cy={matrix[1, 2]:.2f}')
        self.K = matrix
        self.size = (msg.width, msg.height)

    def depth_callback(self, msg):
        """Mark the principal point and show its depth in metres."""
        if self.K is None:
            self.get_logger().warning('Waiting for CameraInfo...', throttle_duration_sec=3.0)
            return
        if msg.encoding not in ('16UC1', '32FC1'):
            self.get_logger().warning(
                f'Unsupported depth encoding: {msg.encoding}', throttle_duration_sec=3.0)
            return
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        depth = depth_in_meters(image, msg.encoding)
        height, width = depth.shape
        u, v = int(self.K[0, 2]), int(self.K[1, 2])
        if self.size != (width, height) or not (0 <= u < width and 0 <= v < height):
            self.get_logger().warning('Check CameraInfo and depth size', throttle_duration_sec=3.0)
            return

        vis = np.clip(np.nan_to_num(depth), 0, NORMALIZE_DEPTH_RANGE)
        gray = (vis / NORMALIZE_DEPTH_RANGE * 255).astype(np.uint8)
        view = cv2.applyColorMap(gray, cv2.COLORMAP_JET)
        view[~np.isfinite(depth) | (depth <= 0)] = 0
        cv2.circle(view, (u, v), 5, (0, 0, 0), -1)
        cv2.line(view, (0, v), (width - 1, v), (0, 0, 0), 1)
        cv2.line(view, (u, 0), (u, height - 1), (0, 0, 0), 1)
        self.annotate(view, depth, u, v)
        self.view = view

    def annotate(self, view, depth, u, v):
        """Display the centre depth in the default viewer."""
        height, width = depth.shape
        z = depth[v, u]
        label = f'{z:.2f} m' if np.isfinite(z) and z > 0 else 'N/A'
        self.get_logger().info(
            f'{width}x{height} | depth at ({u}, {v}) = {label}', throttle_duration_sec=0.5)
        cv2.putText(view, label, (12, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)


def main(args=None):
    """Run the viewer until Q, Escape or Ctrl+C."""
    rclpy.init(args=args)
    node = DepthChecker()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.view is not None:
                cv2.imshow(WINDOW, node.view)
                if cv2.waitKey(1) & 0xFF in (ord('q'), ord('Q'), 27):
                    break
                if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    break
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
