"""
Ball detector node.

Subscribes to RealSense RGB and aligned depth images, detects a soccer ball
via HSV colour segmentation + circularity filtering, and publishes the ball's
3D position in the camera optical frame along with a Boolean detection flag.
"""

import threading
import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool


class BallDetectorNode(Node):

    def __init__(self):
        super().__init__('ball_detector')

        # --- Parameters ---
        self.declare_parameter('image_topic', '/camera/color/image_raw')
        self.declare_parameter('depth_topic', '/camera/aligned_depth_to_color/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')

        # Primary HSV range (default: white ball).  H [0-180], S [0-255], V [0-255]
        self.declare_parameter('hsv_lower_1', [0, 0, 180])
        self.declare_parameter('hsv_upper_1', [180, 40, 255])

        # Optional secondary range (e.g. orange training ball)
        self.declare_parameter('hsv_lower_2', [8, 120, 100])
        self.declare_parameter('hsv_upper_2', [25, 255, 255])
        self.declare_parameter('use_second_range', False)

        self.declare_parameter('min_ball_radius_px', 15)
        self.declare_parameter('max_ball_radius_px', 200)
        self.declare_parameter('min_circularity', 0.65)
        self.declare_parameter('min_depth_m', 0.3)
        self.declare_parameter('max_depth_m', 8.0)
        self.declare_parameter('publish_debug_image', True)

        # --- Internal state ---
        self._bridge = CvBridge()
        self._lock = threading.Lock()
        self._latest_depth: Image | None = None

        self._fx = self._fy = self._cx = self._cy = None
        self._intrinsics_ready = False

        # --- Sensor QoS (best-effort, depth=1) to match RealSense defaults ---
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        img_topic = self.get_parameter('image_topic').value
        depth_topic = self.get_parameter('depth_topic').value
        info_topic = self.get_parameter('camera_info_topic').value

        self.create_subscription(CameraInfo, info_topic,
                                 self._camera_info_cb, qos_profile=sensor_qos)
        self.create_subscription(Image, depth_topic,
                                 self._depth_cb, qos_profile=sensor_qos)
        self.create_subscription(Image, img_topic,
                                 self._rgb_cb, qos_profile=sensor_qos)

        self._pub_position = self.create_publisher(
            PointStamped, '/ball_tracker/ball_position', 10)
        self._pub_detected = self.create_publisher(
            Bool, '/ball_tracker/ball_detected', 10)
        self._pub_debug = self.create_publisher(
            Image, '/ball_tracker/debug_image', 1)

        self.get_logger().info('Ball detector started — waiting for camera intrinsics.')

    # ------------------------------------------------------------------ #
    #  Callbacks                                                           #
    # ------------------------------------------------------------------ #

    def _camera_info_cb(self, msg: CameraInfo):
        if not self._intrinsics_ready:
            self._fx = msg.k[0]
            self._fy = msg.k[4]
            self._cx = msg.k[2]
            self._cy = msg.k[5]
            self._intrinsics_ready = True
            self.get_logger().info(
                f'Camera intrinsics: fx={self._fx:.1f} fy={self._fy:.1f} '
                f'cx={self._cx:.1f} cy={self._cy:.1f}')

    def _depth_cb(self, msg: Image):
        with self._lock:
            self._latest_depth = msg

    def _rgb_cb(self, msg: Image):
        if not self._intrinsics_ready:
            return

        with self._lock:
            depth_msg = self._latest_depth

        bgr = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        detected, cx_px, cy_px, radius = self._detect_ball(bgr)

        self._pub_detected.publish(Bool(data=detected))

        if detected and depth_msg is not None:
            self._publish_3d_position(msg, depth_msg, cx_px, cy_px)

        if self.get_parameter('publish_debug_image').value:
            self._publish_debug(bgr, detected, cx_px, cy_px, radius)

    # ------------------------------------------------------------------ #
    #  Detection                                                           #
    # ------------------------------------------------------------------ #

    def _detect_ball(self, bgr: np.ndarray) -> tuple[bool, int, int, int]:
        """Return (detected, cx_px, cy_px, radius_px)."""
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

        lo1 = np.array(self.get_parameter('hsv_lower_1').value, dtype=np.uint8)
        hi1 = np.array(self.get_parameter('hsv_upper_1').value, dtype=np.uint8)
        mask = cv2.inRange(hsv, lo1, hi1)

        if self.get_parameter('use_second_range').value:
            lo2 = np.array(self.get_parameter('hsv_lower_2').value, dtype=np.uint8)
            hi2 = np.array(self.get_parameter('hsv_upper_2').value, dtype=np.uint8)
            mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lo2, hi2))

        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        min_r = self.get_parameter('min_ball_radius_px').value
        max_r = self.get_parameter('max_ball_radius_px').value
        min_circ = self.get_parameter('min_circularity').value

        best_area = 0
        best: tuple[int, int, int] | None = None

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < math.pi * min_r ** 2:
                continue
            perimeter = cv2.arcLength(cnt, True)
            if perimeter < 1.0:
                continue
            circularity = 4.0 * math.pi * area / (perimeter ** 2)
            if circularity < min_circ:
                continue
            (cx, cy), r = cv2.minEnclosingCircle(cnt)
            if not (min_r <= r <= max_r):
                continue
            if area > best_area:
                best_area = area
                best = (int(cx), int(cy), int(r))

        if best:
            return True, best[0], best[1], best[2]
        return False, 0, 0, 0

    def _publish_3d_position(self, rgb_msg: Image, depth_msg: Image,
                              cx_px: int, cy_px: int):
        depth_img = self._bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')

        # RealSense depth images are uint16 (millimetres) by default
        raw = float(depth_img[cy_px, cx_px])
        if depth_img.dtype == np.uint16:
            depth_m = raw / 1000.0
        else:
            depth_m = raw  # assume already in metres (float32 encoding)

        min_d = self.get_parameter('min_depth_m').value
        max_d = self.get_parameter('max_depth_m').value
        if not (min_d < depth_m < max_d):
            return

        # Camera optical frame: x=right, y=down, z=forward
        x3d = (cx_px - self._cx) * depth_m / self._fx
        y3d = (cy_px - self._cy) * depth_m / self._fy
        z3d = depth_m

        pt = PointStamped()
        pt.header.stamp = rgb_msg.header.stamp
        pt.header.frame_id = rgb_msg.header.frame_id
        pt.point.x = x3d
        pt.point.y = y3d
        pt.point.z = z3d
        self._pub_position.publish(pt)

    def _publish_debug(self, bgr: np.ndarray, detected: bool,
                       cx_px: int, cy_px: int, radius: int):
        debug = bgr.copy()
        if detected:
            cv2.circle(debug, (cx_px, cy_px), radius, (0, 255, 0), 2)
            cv2.circle(debug, (cx_px, cy_px), 5, (0, 0, 255), -1)
            cv2.putText(debug, 'BALL', (cx_px - 20, cy_px - radius - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        else:
            cv2.putText(debug, 'NO BALL', (10, 35),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.1, (0, 0, 255), 2)
        self._pub_debug.publish(
            self._bridge.cv2_to_imgmsg(debug, encoding='bgr8'))


def main(args=None):
    rclpy.init(args=args)
    node = BallDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
