"""Unit tests for the model-based detector's pre/post-processing (no model file)."""
import numpy as np
import pytest

from rover_ball_tracker.ml import model_ball_detector_node as m


def v8_output(dets, nc=80):
    """dets: list of (cx, cy, w, h, class_id, conf) in letterboxed px -> (1, 4+nc, N)."""
    arr = np.zeros((len(dets), 4 + nc), dtype=np.float32)
    for i, (cx, cy, w, h, cid, conf) in enumerate(dets):
        arr[i, :4] = (cx, cy, w, h)
        arr[i, 4 + cid] = conf
    return arr.T[None]


def v5_output(dets, nc=80):
    arr = np.zeros((len(dets), 5 + nc), dtype=np.float32)
    for i, (cx, cy, w, h, cid, conf) in enumerate(dets):
        arr[i, :4] = (cx, cy, w, h)
        arr[i, 4] = 1.0
        arr[i, 5 + cid] = conf
    return arr[None]


class TestLetterbox:

    def test_shape_and_padding(self):
        img = np.zeros((480, 640, 3), dtype=np.uint8)
        out, scale, px, py = m.letterbox(img, 640)
        assert out.shape == (640, 640, 3)
        assert scale == pytest.approx(1.0)
        assert (px, py) == (0, 80)

    def test_downscale(self):
        img = np.zeros((480, 640, 3), dtype=np.uint8)
        out, scale, px, py = m.letterbox(img, 320)
        assert scale == pytest.approx(0.5)
        assert (px, py) == (0, 40)


class TestDecode:

    def test_yolov8_maps_back_to_image_coords(self):
        # 640x480 image letterboxed to 640 (scale 1, pad_y 80): box at image (320,240)
        out = v8_output([(320, 320, 60, 60, 32, 0.9)])
        dets = m.decode_yolo(out, 'yolov8', 32, 0.4, 0.45, 1.0, 0, 80)
        assert len(dets) == 1
        conf, cx, cy, r = dets[0]
        assert (cx, cy, r) == (pytest.approx(320), pytest.approx(240), pytest.approx(30))
        assert conf == pytest.approx(0.9)

    def test_scale_applied(self):
        out = v8_output([(160, 160, 30, 30, 32, 0.9)])
        _, cx, cy, r = m.decode_yolo(out, 'yolov8', 32, 0.4, 0.45, 0.5, 0, 40)[0]
        assert (cx, cy, r) == (pytest.approx(320), pytest.approx(240), pytest.approx(30))

    def test_yolov5_layout(self):
        out = v5_output([(320, 320, 60, 60, 32, 0.8)])
        dets = m.decode_yolo(out, 'yolov5', 32, 0.4, 0.45, 1.0, 0, 80)
        assert len(dets) == 1 and dets[0][0] == pytest.approx(0.8)

    def test_wrong_class_filtered(self):
        out = v8_output([(320, 320, 60, 60, 0, 0.95)])   # a person
        assert m.decode_yolo(out, 'yolov8', 32, 0.4, 0.45, 1.0, 0, 0) == []

    def test_any_class_when_negative(self):
        out = v8_output([(320, 320, 60, 60, 0, 0.95)])
        assert len(m.decode_yolo(out, 'yolov8', -1, 0.4, 0.45, 1.0, 0, 0)) == 1

    def test_low_confidence_filtered(self):
        out = v8_output([(320, 320, 60, 60, 32, 0.2)])
        assert m.decode_yolo(out, 'yolov8', 32, 0.4, 0.45, 1.0, 0, 0) == []

    def test_nms_removes_duplicates_and_sorts(self):
        out = v8_output([(300, 300, 60, 60, 32, 0.6),
                         (302, 301, 60, 60, 32, 0.9),     # overlapping duplicate
                         (500, 100, 40, 40, 32, 0.7)])
        dets = m.decode_yolo(out, 'yolov8', 32, 0.4, 0.45, 1.0, 0, 0)
        assert len(dets) == 2
        assert [round(d[0], 1) for d in dets] == [0.9, 0.7]

    def test_class_out_of_range_raises(self):
        out = v8_output([(1, 1, 1, 1, 0, 0.9)], nc=3)
        with pytest.raises(ValueError):
            m.decode_yolo(out, 'yolov8', 32, 0.4, 0.45, 1.0, 0, 0)

    def test_unknown_format_raises(self):
        with pytest.raises(ValueError):
            m.decode_yolo(v8_output([(1, 1, 1, 1, 0, 0.9)]), 'nope', 0, 0.4, 0.45, 1.0, 0, 0)


class TestNode:

    @pytest.fixture
    def node(self):
        return m.ModelBallDetectorNode()

    def test_no_model_reports_no_ball(self, node):
        assert node._net is None
        assert node._detect_ball(np.zeros((480, 640, 3), np.uint8)) == (False, 0, 0, 0)

    def test_missing_model_file_raises(self, node):
        node.set_parameter('model_path', '/nonexistent/model.onnx')
        with pytest.raises(FileNotFoundError):
            node._load_model()

    def test_detect_uses_model_output(self, node, monkeypatch):
        node._net = object()
        out = v8_output([(320, 320, 80, 80, 32, 0.9)])
        monkeypatch.setattr(node, '_infer', lambda bgr: (out, 1.0, 0, 80))
        detected, cx, cy, r = node._detect_ball(np.zeros((480, 640, 3), np.uint8))
        assert detected and (cx, cy, r) == (320, 240, 40)

    def test_radius_limits_applied(self, node, monkeypatch):
        node._net = object()
        out = v8_output([(320, 320, 10, 10, 32, 0.9)])   # r=5 < min_ball_radius_px
        monkeypatch.setattr(node, '_infer', lambda bgr: (out, 1.0, 0, 80))
        assert node._detect_ball(np.zeros((480, 640, 3), np.uint8))[0] is False

    def test_falls_through_to_next_valid_detection(self, node, monkeypatch):
        node._net = object()
        out = v8_output([(100, 100, 10, 10, 32, 0.95),    # best but too small
                         (400, 300, 80, 80, 32, 0.8)])
        monkeypatch.setattr(node, '_infer', lambda bgr: (out, 1.0, 0, 80))
        detected, cx, cy, r = node._detect_ball(np.zeros((480, 640, 3), np.uint8))
        assert detected and cx == 400

    def test_without_model_publishes_nothing(self, node):
        node._intrinsics_ready = True
        node._rgb_cb(object())
        assert node._pub_detected.messages == []
