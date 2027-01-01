# Model-based ball detector

`model_ball_detector_node.py` is a drop-in alternative to the HSV detector
(`ball_detector_node.py`). It finds the ball with a **YOLO object-detection
model** instead of colour segmentation, which is far more robust to lighting,
glare, and white walls/sky that fool the HSV filter.

Everything else is unchanged: it runs as the node `ball_detector`, subscribes to
the same RealSense topics, publishes the same
`/ball_tracker/ball_detected`, `/ball_tracker/ball_position` and
`/ball_tracker/debug_image`, and reuses the same depth sampling, RGB/depth
pairing and camera back-projection (it subclasses `BallDetectorNode` and only
overrides `_detect_ball`). The rover controller needs no changes.

Inference uses OpenCV's `cv2.dnn` on an ONNX file, so there are **no new Python
dependencies** (no PyTorch / onnxruntime on the rover).

## 1. Get a model

**Quick start — pretrained COCO model.** COCO has a `sports ball` class (id 32),
which is the default `ball_class_id`. On any machine with `ultralytics`:

```bash
pip install ultralytics
yolo export model=yolov8n.pt format=onnx imgsz=640 opset=12
# -> yolov8n.onnx   (copy it to the rover, e.g. ~/models/yolov8n.onnx)
```

**Better — fine-tune on your ball.** Pretrained COCO models often miss a ball
that is small, orange, or half-occluded on grass. Collect a few hundred frames
from the rover camera (e.g. record the `/camera/color/image_raw` bag), label them
with a single class `ball` (Roboflow, CVAT, Label Studio), then:

```bash
yolo train model=yolov8n.pt data=ball.yaml imgsz=640 epochs=100
yolo export model=runs/detect/train/weights/best.pt format=onnx imgsz=640 opset=12
```

Then set `ball_class_id: 0` (single-class model) or `-1` (accept any class).

Supported output layouts (set `model_format`):

| `model_format` | Model | Output tensor |
|---|---|---|
| `yolov8` (default) | YOLOv8 / YOLO11 | `(1, 4+nc, N)` |
| `yolov5` | YOLOv5 | `(1, N, 5+nc)` |

The model must be exported with a **fixed square input** matching
`model_input_size` (default 640). Use a smaller size (e.g. 320) on weak
hardware; export and set the parameter to match.

## 2. Run it

Set `model_path` in `config/params.yaml` (under `ball_detector:`), or copy that
file and pass it with `params_file:=`, then select the model detector:

```bash
ros2 launch rover_ball_tracker ball_tracker.launch.py detector:=model
# or with your own params file:
ros2 launch rover_ball_tracker ball_tracker.launch.py detector:=model \
  params_file:=/home/you/my_params.yaml
```

(`detector:=hsv` is the default and runs the original detector.)

Or run the node by hand:

```bash
ros2 run rover_ball_tracker ball_detector_model --ros-args \
  --params-file config/params.yaml -p model_path:=/home/you/models/best.onnx
```

> Don't run both detectors at once — they share a node name and topics.

Watch `/ball_tracker/debug_image` (e.g. `rqt_image_view`) to check detections.

## 3. Parameters

All parameters of the HSV detector still apply (topics, `min/max_ball_radius_px`,
`min/max_depth_m`, `max_depth_sync_s`, `publish_debug_image`, ...), except the
`hsv_*` and `min_circularity` ones, which are ignored. Additional ones:

| Parameter | Default | Description |
|---|---|---|
| `model_path` | `""` | Path to the `.onnx` file. **Required.** Empty → node logs an error and publishes nothing, so the rover will not start; a non-existent path raises at startup. |
| `model_format` | `yolov8` | `yolov8` or `yolov5` (see table above). |
| `model_input_size` | `640` | Square network input edge in pixels; must match the export. |
| `ball_class_id` | `32` | Class to track (COCO `sports ball`). `-1` = any class. |
| `model_conf_threshold` | `0.40` | Minimum class confidence. Lower → more detections, more false positives. |
| `model_nms_threshold` | `0.45` | IoU threshold for non-max suppression. |
| `model_use_cuda` | `false` | Use OpenCV's CUDA backend (needs an OpenCV build with CUDA, e.g. on Jetson). The `opencv-python-headless` wheel is CPU-only. |

The best-confidence detection that passes the radius limits is reported, and its
box centre/half-extent become the ball centre/radius.

## 4. Performance notes

- `yolov8n` at 640×640 on a CPU-only companion computer is typically a few to
  ~15 FPS, depending on the board. The detector processes the latest RGB frame
  synchronously, so slow inference lowers the detection rate (it does not queue
  frames: the QoS depth is 1). Reduce `model_input_size` or use CUDA if needed.
- The controller treats a ball as lost after `ball_lost_timeout_s` (default
  2 s); keep detection latency well below that.

## 5. Tests

`tests/test_model_ball_detector.py` covers the pre/post-processing (letterbox,
YOLOv8/v5 decoding, NMS, class filter, coordinate mapping) with synthetic
tensors, so it needs no model file and no ROS: `python3 -m pytest tests`.
The network itself has **not** been exercised against a real model here —
validate with your exported `.onnx` and the debug image before driving.
