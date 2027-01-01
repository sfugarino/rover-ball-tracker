"""
TensorFlow model-based ball detector node.

Drop-in replacement for ``ball_detector_node.BallDetectorNode``: same node name
(``ball_detector``), topics, parameter-file section and 3D back-projection /
depth handling.  Only the 2D detection step differs -- it runs a TensorFlow 2
object-detection SavedModel (e.g. SSD MobileNet / EfficientDet from the TF2
Object Detection API or TF Hub) instead of HSV segmentation.

TensorFlow is imported lazily, so this module can be imported (and its pure
helpers tested) without TensorFlow installed.  See tf_model/README.md.
"""

import os

import cv2
import numpy as np
import rclpy

from rover_ball_tracker.ball_detector_node import BallDetectorNode

# "sports ball" in the 1-indexed COCO label map used by TF Object Detection
# API models (mscoco_label_map.pbtxt).  NB: differs from YOLO's 0-indexed 32.
TF_COCO_SPORTS_BALL = 37


def parse_detections(boxes, scores, classes, class_id: int,
                     score_thresh: float, img_w: int, img_h: int):
    """Convert TF OD-API outputs to pixel-space detections.

    boxes   (N, 4) normalised [ymin, xmin, ymax, xmax]
    scores  (N,)   classes (N,) (float or int class ids)
    class_id < 0 accepts any class.

    Returns [(score, cx, cy, radius), ...] in image pixels, best score first.
    """
    boxes = np.asarray(boxes, dtype=np.float64).reshape(-1, 4)
    scores = np.asarray(scores, dtype=np.float64).reshape(-1)
    classes = np.asarray(classes).reshape(-1).astype(np.int64)

    results = []
    for (ymin, xmin, ymax, xmax), score, cls in zip(boxes, scores, classes):
        if score < score_thresh:
            continue
        if class_id >= 0 and cls != class_id:
            continue
        x0, x1 = xmin * img_w, xmax * img_w
        y0, y1 = ymin * img_h, ymax * img_h
        results.append((float(score),
                        float((x0 + x1) / 2.0),
                        float((y0 + y1) / 2.0),
                        float(((x1 - x0) + (y1 - y0)) / 4.0)))   # mean half-extent
    results.sort(key=lambda r: -r[0])
    return results


class TfBallDetectorNode(BallDetectorNode):

    def __init__(self):
        super().__init__('ball_detector')

        self.declare_parameter('tf_model_dir', '')            # SavedModel directory (required)
        self.declare_parameter('tf_class_id', TF_COCO_SPORTS_BALL)   # -1 = any class
        self.declare_parameter('tf_score_threshold', 0.40)
        # 0 = feed the camera frame as-is (OD-API models resize internally);
        # >0 = resize to a square of this size first (cheaper on big frames).
        self.declare_parameter('tf_input_size', 0)

        self._tf = None
        self._model = None
        self._input_name = None
        self._load_model()

    # ------------------------------------------------------------------ #

    def _load_model(self):
        path = os.path.expanduser(self.get_parameter('tf_model_dir').value)
        if not path:
            self.get_logger().error(
                "Parameter 'tf_model_dir' is empty — the rover will not start. "
                'Set it to a TF2 SavedModel directory (see tf_model/README.md).')
            return
        if not os.path.isdir(path):
            raise FileNotFoundError(f'tf_model_dir is not a directory: {path}')

        try:
            import tensorflow as tf
        except ImportError as exc:
            raise RuntimeError(
                'TensorFlow is not installed. Install it with '
                '`pip install tensorflow` (see tf_model/README.md).') from exc

        self._tf = tf
        loaded = tf.saved_model.load(path)
        sigs = getattr(loaded, 'signatures', None)
        if sigs and 'serving_default' in sigs:
            self._model = sigs['serving_default']
            # Signature functions take keyword args; find the input's name.
            kwargs = self._model.structured_input_signature[1]
            self._input_name = next(iter(kwargs))
        else:
            self._model = loaded      # plain callable (e.g. Keras-style export)
            self._input_name = None

        # Warm up so the first real frame doesn't pay graph-tracing latency.
        size = int(self.get_parameter('tf_input_size').value) or 320
        self._infer(np.zeros((size, size, 3), dtype=np.uint8))
        self.get_logger().info(f'Loaded TensorFlow model: {path}')

    def _infer(self, rgb: np.ndarray):
        """Run the model on an RGB uint8 image; returns (boxes, scores, classes)."""
        tensor = self._tf.convert_to_tensor(rgb[np.newaxis, ...], dtype=self._tf.uint8)
        if self._input_name is not None:
            out = self._model(**{self._input_name: tensor})
        else:
            out = self._model(tensor)
        n = int(np.asarray(out['num_detections'])[0]) if 'num_detections' in out else None
        boxes = np.asarray(out['detection_boxes'])[0]
        scores = np.asarray(out['detection_scores'])[0]
        classes = np.asarray(out['detection_classes'])[0]
        if n is not None:
            boxes, scores, classes = boxes[:n], scores[:n], classes[:n]
        return boxes, scores, classes

    def _ready(self) -> bool:
        return self._model is not None

    def _detect_ball(self, bgr: np.ndarray) -> tuple[bool, int, int, int]:
        """Return (detected, cx_px, cy_px, radius_px) from the model."""
        if self._model is None:
            return False, 0, 0, 0

        h, w = bgr.shape[:2]
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        size = int(self.get_parameter('tf_input_size').value)
        if size > 0:
            rgb = cv2.resize(rgb, (size, size), interpolation=cv2.INTER_LINEAR)

        boxes, scores, classes = self._infer(rgb)
        dets = parse_detections(
            boxes, scores, classes,
            int(self.get_parameter('tf_class_id').value),
            float(self.get_parameter('tf_score_threshold').value), w, h)

        min_r = self.get_parameter('min_ball_radius_px').value
        max_r = self.get_parameter('max_ball_radius_px').value
        for _score, cx, cy, r in dets:               # best score first
            if not (min_r <= r <= max_r):
                continue
            if not (0 <= cx < w and 0 <= cy < h):
                continue
            return True, int(cx), int(cy), int(r)
        return False, 0, 0, 0


def main(args=None):
    rclpy.init(args=args)
    node = TfBallDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
