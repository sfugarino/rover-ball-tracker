"""Unit tests for the TensorFlow detector (no TensorFlow or model file needed)."""
import numpy as np
import pytest

from rover_ball_tracker.tf_model import tf_ball_detector_node as t

IMG = np.zeros((480, 640, 3), np.uint8)


class TestParseDetections:

    def test_box_to_pixels(self):
        # box covering x 280..360, y 200..280 of a 640x480 image
        boxes = [[200 / 480, 280 / 640, 280 / 480, 360 / 640]]
        dets = t.parse_detections(boxes, [0.9], [37], 37, 0.4, 640, 480)
        score, cx, cy, r = dets[0]
        assert (cx, cy, r) == (pytest.approx(320), pytest.approx(240), pytest.approx(40))
        assert score == pytest.approx(0.9)

    def test_filters_class_and_score_and_sorts(self):
        boxes = [[0, 0, .1, .1]] * 4
        dets = t.parse_detections(boxes, [0.6, 0.9, 0.95, 0.2], [37., 37., 1., 37.],
                                  37, 0.4, 100, 100)
        assert [round(d[0], 2) for d in dets] == [0.9, 0.6]

    def test_any_class(self):
        dets = t.parse_detections([[0, 0, .1, .1]], [0.9], [1], -1, 0.4, 100, 100)
        assert len(dets) == 1

    def test_empty(self):
        assert t.parse_detections(np.zeros((0, 4)), [], [], 37, 0.4, 10, 10) == []


class TestNode:

    @pytest.fixture
    def node(self):
        return t.TfBallDetectorNode()

    def fake(self, node, monkeypatch, boxes, scores, classes):
        node._model = object()
        seen = {}

        def infer(rgb):
            seen['shape'] = rgb.shape
            seen['rgb'] = rgb
            return np.array(boxes), np.array(scores), np.array(classes)
        monkeypatch.setattr(node, '_infer', infer)
        return seen

    def test_no_model_reports_no_ball(self, node):
        assert node._model is None
        assert node._detect_ball(IMG) == (False, 0, 0, 0)

    def test_missing_dir_raises(self, node):
        node.set_parameter('tf_model_dir', '/nonexistent/saved_model')
        with pytest.raises(FileNotFoundError):
            node._load_model()

    def test_detects_ball(self, node, monkeypatch):
        self.fake(node, monkeypatch, [[200/480, 280/640, 280/480, 360/640]], [0.9], [37])
        assert node._detect_ball(IMG) == (True, 320, 240, 40)

    def test_wrong_class_not_detected(self, node, monkeypatch):
        self.fake(node, monkeypatch, [[.4, .4, .6, .6]], [0.9], [1])
        assert node._detect_ball(IMG)[0] is False

    def test_radius_limits_applied(self, node, monkeypatch):
        self.fake(node, monkeypatch, [[.5, .5, .51, .51]], [0.9], [37])  # tiny
        assert node._detect_ball(IMG)[0] is False

    def test_passes_rgb_not_bgr(self, node, monkeypatch):
        seen = self.fake(node, monkeypatch, [[.4, .4, .6, .6]], [0.9], [37])
        img = np.zeros((480, 640, 3), np.uint8)
        img[..., 0] = 255                       # pure blue in BGR
        node._detect_ball(img)
        assert seen['rgb'][0, 0].tolist() == [0, 0, 255]   # blue in RGB

    def test_input_size_resizes(self, node, monkeypatch):
        node.set_parameter('tf_input_size', 320)
        seen = self.fake(node, monkeypatch, [[.4, .4, .6, .6]], [0.9], [37])
        node._detect_ball(IMG)
        assert seen['shape'] == (320, 320, 3)

    def test_without_model_publishes_nothing(self, node):
        node._intrinsics_ready = True
        node._rgb_cb(object())
        assert node._pub_detected.messages == []
