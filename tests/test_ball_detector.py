"""Unit tests for BallDetectorNode — TESTPLAN.md sections 1.1 and 1.5."""
import cv2
import numpy as np
import pytest

from rover_ball_tracker.ball_detector_node import BallDetectorNode


@pytest.fixture
def node():
    return BallDetectorNode()


def blank_image(height=480, width=640):
    return np.zeros((height, width, 3), dtype=np.uint8)


def orange_bgr():
    hsv = np.uint8([[[16, 200, 200]]])
    return cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)[0, 0].tolist()


class TestDetectBall:

    def test_white_ball_on_dark_background(self, node):
        img = blank_image()
        cv2.circle(img, (320, 240), 40, (255, 255, 255), -1)

        detected, cx, cy, radius = node._detect_ball(img)

        assert detected is True
        assert abs(cx - 320) <= 5
        assert abs(cy - 240) <= 5

    def test_orange_ball_second_range_enabled(self, node):
        node.set_parameter('use_second_range', True)
        img = blank_image()
        cv2.circle(img, (300, 200), 35, orange_bgr(), -1)

        detected, *_ = node._detect_ball(img)

        assert detected is True

    def test_no_ball_present(self, node):
        img = np.full((480, 640, 3), 100, dtype=np.uint8)

        detected, *_ = node._detect_ball(img)

        assert detected is False

    def test_ball_too_small(self, node):
        img = blank_image()
        cv2.circle(img, (320, 240), 5, (255, 255, 255), -1)

        detected, *_ = node._detect_ball(img)

        assert detected is False

    def test_ball_too_large(self, node):
        img = blank_image(height=700, width=700)
        cv2.circle(img, (350, 350), 250, (255, 255, 255), -1)

        detected, *_ = node._detect_ball(img)

        assert detected is False

    def test_non_circular_blob_rejected(self, node):
        img = blank_image()
        cv2.rectangle(img, (200, 200), (400, 260), (255, 255, 255), -1)

        detected, *_ = node._detect_ball(img)

        assert detected is False

    def test_multiple_circles_returns_larger(self, node):
        img = blank_image()
        cv2.circle(img, (150, 150), 30, (255, 255, 255), -1)
        cv2.circle(img, (450, 350), 60, (255, 255, 255), -1)

        detected, cx, cy, radius = node._detect_ball(img)

        assert detected is True
        assert abs(cx - 450) <= 5
        assert abs(cy - 350) <= 5

    def test_ball_near_image_edge_detected(self, node):
        img = blank_image()
        cv2.circle(img, (30, 30), 20, (255, 255, 255), -1)

        detected, cx, cy, radius = node._detect_ball(img)

        assert detected is True
        assert abs(cx - 30) <= 5
        assert abs(cy - 30) <= 5


class FakeHeader:
    def __init__(self):
        self.stamp = 'stamp-0'
        self.frame_id = 'camera_color_optical_frame'


class FakeRgbMsg:
    def __init__(self):
        self.header = FakeHeader()


def depth_image(value_mm, height=480, width=640):
    img = np.zeros((height, width), dtype=np.uint16)
    img[:] = value_mm
    return img


class TestPublish3DPosition:

    def _calibrated_node(self, node):
        node._fx = 615.0
        node._fy = 615.0
        node._cx = 320.0
        node._cy = 240.0
        return node

    def test_ball_at_centre_2m_depth(self, node):
        self._calibrated_node(node)
        node._publish_3d_position(FakeRgbMsg(), depth_image(2000), 320, 240)

        published = node._pub_position.messages
        assert len(published) == 1
        pt = published[0].point
        assert pt.x == pytest.approx(0.0, abs=1e-6)
        assert pt.y == pytest.approx(0.0, abs=1e-6)
        assert pt.z == pytest.approx(2.0)

    def test_ball_left_of_centre(self, node):
        self._calibrated_node(node)
        node._publish_3d_position(FakeRgbMsg(), depth_image(1000), 220, 240)

        pt = node._pub_position.messages[0].point
        assert pt.x < 0
        assert pt.z == pytest.approx(1.0)

    def test_depth_below_min_not_published(self, node):
        self._calibrated_node(node)
        node._publish_3d_position(FakeRgbMsg(), depth_image(100), 320, 240)

        assert node._pub_position.messages == []

    def test_depth_above_max_not_published(self, node):
        self._calibrated_node(node)
        node._publish_3d_position(FakeRgbMsg(), depth_image(9000), 320, 240)

        assert node._pub_position.messages == []

    def test_zero_depth_not_published(self, node):
        self._calibrated_node(node)
        node._publish_3d_position(FakeRgbMsg(), depth_image(0), 320, 240)

        assert node._pub_position.messages == []
