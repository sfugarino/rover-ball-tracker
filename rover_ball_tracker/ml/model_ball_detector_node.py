"""
Model-based ball detector node.

Drop-in replacement for ``ball_detector_node.BallDetectorNode``: same node name
(``ball_detector``), topics, parameters file section and 3D back-projection /
depth handling.  Only the 2D detection step differs -- instead of HSV
segmentation it runs a YOLO object-detection model exported to ONNX, using
OpenCV's ``cv2.dnn`` module (no extra Python dependencies).

See ml/README.md for how to obtain / train / export a model.
"""

import os

import cv2
import numpy as np
import rclpy

from rover_ball_tracker.ball_detector_node import BallDetectorNode

# COCO class index for "sports ball".
COCO_SPORTS_BALL = 32


# ---------------------------------------------------------------------- #
#  Pure helpers (no ROS) -- unit-testable                                  #
# ---------------------------------------------------------------------- #

def letterbox(img: np.ndarray, size: int):
    """Resize keeping aspect ratio and pad to size×size.

    Returns (padded_image, scale, pad_x, pad_y)."""
    h, w = img.shape[:2]
    scale = min(size / h, size / w)
    new_w, new_h = int(round(w * scale)), int(round(h * scale))
    resized = cv2.resize(img, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    pad_x = (size - new_w) // 2
    pad_y = (size - new_h) // 2
    out = np.full((size, size, 3), 114, dtype=np.uint8)
    out[pad_y:pad_y + new_h, pad_x:pad_x + new_w] = resized
    return out, scale, pad_x, pad_y


def decode_yolo(output: np.ndarray, model_format: str, class_id: int,
                conf_thresh: float, nms_thresh: float,
                scale: float, pad_x: int, pad_y: int):
    """Decode a raw YOLO ONNX output tensor.

    model_format:
      'yolov8' -> (1, 4+nc, N)   rows: cx, cy, w, h, class scores...
      'yolov5' -> (1, N, 5+nc)   rows: cx, cy, w, h, objectness, class scores...
    class_id < 0 accepts any class.

    Returns a list of (confidence, cx, cy, radius) in ORIGINAL image pixels,
    after NMS, sorted by confidence (best first).
    """
    out = np.squeeze(output, axis=0)
    if model_format == 'yolov8':
        out = out.T                                  # -> (N, 4+nc)
        boxes, scores_all = out[:, :4], out[:, 4:]
    elif model_format == 'yolov5':
        boxes, scores_all = out[:, :4], out[:, 5:] * out[:, 4:5]
    else:
        raise ValueError(f'unknown model_format {model_format!r}')

    if class_id >= 0:
        if class_id >= scores_all.shape[1]:
            raise ValueError(
                f'ball_class_id={class_id} but model has {scores_all.shape[1]} classes')
        conf = scores_all[:, class_id]
    else:
        conf = scores_all.max(axis=1)

    keep = conf >= conf_thresh
    boxes, conf = boxes[keep], conf[keep]
    if len(conf) == 0:
        return []

    # cx,cy,w,h (letterboxed input px) -> x,y,w,h top-left for NMS
    xywh = np.stack([boxes[:, 0] - boxes[:, 2] / 2,
                     boxes[:, 1] - boxes[:, 3] / 2,
                     boxes[:, 2], boxes[:, 3]], axis=1)
    idx = cv2.dnn.NMSBoxes(xywh.tolist(), conf.tolist(), conf_thresh, nms_thresh)
    idx = np.array(idx).reshape(-1)

    results = []
    for i in idx:
        cx = (boxes[i, 0] - pad_x) / scale
        cy = (boxes[i, 1] - pad_y) / scale
        radius = (boxes[i, 2] + boxes[i, 3]) / 4.0 / scale   # mean half-extent
        results.append((float(conf[i]), float(cx), float(cy), float(radius)))
    results.sort(key=lambda r: -r[0])
    return results


# ---------------------------------------------------------------------- #
#  Node                                                                    #
# ---------------------------------------------------------------------- #

class ModelBallDetectorNode(BallDetectorNode):

    def __init__(self):
        super().__init__('ball_detector')

        self.declare_parameter('model_path', '')           # .onnx file (required)
        self.declare_parameter('model_format', 'yolov8')   # 'yolov8' | 'yolov5'
        self.declare_parameter('model_input_size', 640)    # square input edge, px
        self.declare_parameter('ball_class_id', COCO_SPORTS_BALL)  # -1 = any class
        self.declare_parameter('model_conf_threshold', 0.40)
        self.declare_parameter('model_nms_threshold', 0.45)
        self.declare_parameter('model_use_cuda', False)    # needs OpenCV built with CUDA

        self._net = None
        self._load_model()

    def _load_model(self):
        path = os.path.expanduser(self.get_parameter('model_path').value)
        if not path:
            self.get_logger().error(
                "Parameter 'model_path' is empty — the rover will not start. "
                'Set it to a YOLO .onnx file (see rover_ball_tracker/ml/README.md).')
            return
        if not os.path.isfile(path):
            raise FileNotFoundError(f'model_path does not exist: {path}')

        net = cv2.dnn.readNetFromONNX(path)
        if self.get_parameter('model_use_cuda').value:
            net.setPreferableBackend(cv2.dnn.DNN_BACKEND_CUDA)
            net.setPreferableTarget(cv2.dnn.DNN_TARGET_CUDA)
        else:
            net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
            net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
        self._net = net
        self.get_logger().info(f'Loaded detection model: {path}')

    def _infer(self, bgr: np.ndarray):
        """Run the network; returns (raw_output, scale, pad_x, pad_y)."""
        size = int(self.get_parameter('model_input_size').value)
        padded, scale, pad_x, pad_y = letterbox(bgr, size)
        blob = cv2.dnn.blobFromImage(padded, 1.0 / 255.0, (size, size),
                                     swapRB=True, crop=False)
        self._net.setInput(blob)
        return self._net.forward(), scale, pad_x, pad_y

    def _ready(self) -> bool:
        return self._net is not None

    def _detect_ball(self, bgr: np.ndarray) -> tuple[bool, int, int, int]:
        """Return (detected, cx_px, cy_px, radius_px) from the model."""
        if self._net is None:
            return False, 0, 0, 0

        output, scale, pad_x, pad_y = self._infer(bgr)
        dets = decode_yolo(
            output,
            self.get_parameter('model_format').value,
            int(self.get_parameter('ball_class_id').value),
            float(self.get_parameter('model_conf_threshold').value),
            float(self.get_parameter('model_nms_threshold').value),
            scale, pad_x, pad_y)

        min_r = self.get_parameter('min_ball_radius_px').value
        max_r = self.get_parameter('max_ball_radius_px').value
        h, w = bgr.shape[:2]
        for _conf, cx, cy, r in dets:                # best confidence first
            if not (min_r <= r <= max_r):
                continue
            if not (0 <= cx < w and 0 <= cy < h):
                continue
            return True, int(cx), int(cy), int(r)
        return False, 0, 0, 0


def main(args=None):
    rclpy.init(args=args)
    node = ModelBallDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
