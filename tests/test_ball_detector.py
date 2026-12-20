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


# ---------------------------------------------------------------------------
# Depth sampling and RGB/depth pairing
# ---------------------------------------------------------------------------

class Stamp:
    def __init__(self, t):
        self.sec = int(t)
        self.nanosec = int((t - int(t)) * 1e9)


class StampedMsg:
    def __init__(self, t, frame_id='cam'):
        from rover_ball_tracker import ball_detector_node  # noqa: F401
        self.header = type('H', (), {})()
        self.header.stamp = Stamp(t)
        self.header.frame_id = frame_id
        self.cv_array = None


class TestDepthSampling:

    def test_zero_centre_pixel_uses_surrounding_median(self, node):
        d = depth_image(2000)
        d[240, 320] = 0                      # invalid pixel exactly at centre
        assert node._sample_depth_m(d, 320, 240, 40) == pytest.approx(2.0)

    def test_outliers_rejected_by_median(self, node):
        d = depth_image(2000)
        d[235:240, 315:325] = 500            # a few near speckles
        assert node._sample_depth_m(d, 320, 240, 40) == pytest.approx(2.0)

    def test_mostly_invalid_patch_returns_none(self, node):
        assert node._sample_depth_m(depth_image(0), 320, 240, 40) is None

    def test_centre_outside_image_is_clamped_not_raised(self, node):
        d = depth_image(2000)
        assert node._sample_depth_m(d, 9999, 9999, 40) == pytest.approx(2.0)

    def test_scales_coordinates_when_resolutions_differ(self, node):
        d = depth_image(1500, height=240, width=320)
        assert node._sample_depth_m(d, 600, 400, 40, rgb_shape=(480, 640, 3)) \
            == pytest.approx(1.5)


class TestDepthPairing:

    def _node_with_depths(self, node, times):
        for t in times:
            node._depth_cb(StampedMsg(t))

    def test_picks_closest_stamp(self, node):
        self._node_with_depths(node, [10.00, 10.03, 10.06])
        got = node._match_depth(StampedMsg(10.04))
        assert node._stamp_s(got) == pytest.approx(10.03)

    def test_rejects_depth_too_far_in_time(self, node):
        self._node_with_depths(node, [10.0])
        assert node._match_depth(StampedMsg(11.0)) is None

    def test_no_depth_yet(self, node):
        assert node._match_depth(StampedMsg(1.0)) is None
