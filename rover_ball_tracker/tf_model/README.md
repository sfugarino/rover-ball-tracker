# TensorFlow model-based ball detector

`tf_ball_detector_node.py` is a drop-in alternative to the HSV detector
(`ball_detector_node.py`) that finds the ball with a **TensorFlow 2
object-detection SavedModel**. (There is also a YOLO/ONNX version in
`../ml/` that needs no TensorFlow — use whichever suits your model.)

Everything else is unchanged: it runs as the node `ball_detector`, subscribes to
the same RealSense topics and publishes the same `/ball_tracker/ball_detected`,
`/ball_tracker/ball_position` and `/ball_tracker/debug_image`. It subclasses
`BallDetectorNode` and only overrides the 2D detection step, so depth sampling,
RGB/depth pairing, back-projection and the rover controller are unchanged.

TensorFlow is imported lazily, so the rest of the package (and the unit tests)
work without it installed.

## 1. Install TensorFlow

```bash
source .venv/bin/activate
pip install tensorflow          # CPU
# GPU: see https://www.tensorflow.org/install/pip ; on Jetson use NVIDIA's wheels
```

TensorFlow pins a NumPy version range; if `pip` changes NumPy, rebuild/re-test
against your ROS `cv_bridge`.

## 2. Get a model

The node expects a **TF2 SavedModel directory** (contains `saved_model.pb` and
`variables/`) with the TF Object Detection API output signature:

| Output | Shape | Meaning |
|---|---|---|
| `detection_boxes` | `(1, N, 4)` | normalised `[ymin, xmin, ymax, xmax]` |
| `detection_scores` | `(1, N)` | confidence |
| `detection_classes` | `(1, N)` | class ids |
| `num_detections` | `(1,)` | optional; used to trim padding |

and a single `uint8` input `(1, H, W, 3)` in **RGB** (the node converts from the
camera's BGR).

**Quick start — pretrained COCO model.** Download e.g. *SSD MobileNet V2 FPNLite
320x320* from the
[TF2 Detection Model Zoo](https://github.com/tensorflow/models/blob/master/research/object_detection/g3doc/tf2_detection_zoo.md)
or a TF Hub object-detection model, and extract it:

```bash
tar xzf ssd_mobilenet_v2_fpnlite_320x320_coco17_tpu-8.tar.gz
# model dir = .../ssd_mobilenet_v2_fpnlite_320x320_coco17_tpu-8/saved_model
```

COCO includes `sports ball`, which is class **37** in this 1-indexed label map
(the default `tf_class_id`). Note this differs from YOLO's 0-indexed 32.

**Better — fine-tune on your ball.** Pretrained COCO models often miss a ball
that is small, orange, or half-occluded on grass. Label a few hundred frames from
the rover camera and fine-tune with the
[TF2 Object Detection API](https://github.com/tensorflow/models/tree/master/research/object_detection),
export with `exporter_main_v2.py`, and set `tf_class_id` to your class's id
(typically `1` for a single-class model), or `-1` to accept any class.

## 3. Run it

Set `tf_model_dir` in `config/params.yaml` (under `ball_detector:`) or use your
own copy via `params_file:=`, then:

```bash
ros2 launch rover_ball_tracker ball_tracker.launch.py detector:=tf
# or:
ros2 launch rover_ball_tracker ball_tracker.launch.py detector:=tf \
  params_file:=/home/you/my_params.yaml
```

Or run the node by hand:

```bash
ros2 run rover_ball_tracker ball_detector_tf --ros-args \
  --params-file config/params.yaml -p tf_model_dir:=/home/you/models/ssd/saved_model
```

> Don't run two detectors at once — they share a node name and topics.

Watch `/ball_tracker/debug_image` (e.g. `rqt_image_view`) to check detections.

## 4. Parameters

All parameters of the HSV detector still apply (topics, `min/max_ball_radius_px`,
`min/max_depth_m`, `max_depth_sync_s`, `publish_debug_image`, ...) except the
`hsv_*` and `min_circularity` ones, which are ignored. Additional ones:

| Parameter | Default | Description |
|---|---|---|
| `tf_model_dir` | `""` | SavedModel directory. **Required.** Empty → node logs an error and publishes nothing, so the rover will not start; a missing directory raises at startup; missing TensorFlow raises with install instructions. |
| `tf_class_id` | `37` | Class to track (COCO `sports ball`, 1-indexed). `-1` = any class. |
| `tf_score_threshold` | `0.40` | Minimum confidence. Lower → more detections, more false positives. |
| `tf_input_size` | `0` | `0` = send the camera frame unchanged (OD-API models resize internally). `>0` = resize to a square of this size first, which can save time on large frames. |

The best-scoring detection that passes the radius limits is reported; its box
centre and mean half-extent become the ball centre and radius.

## 5. Performance notes

- The model is warmed up at startup, so the first frame isn't slow.
- Inference runs synchronously on the latest RGB frame (QoS depth 1), so a slow
  model lowers the detection rate rather than queueing frames. The controller
  treats the ball as lost after `ball_lost_timeout_s` (default 2 s).
- To force CPU on a GPU machine: `CUDA_VISIBLE_DEVICES=-1 ros2 launch ...`.
- TensorFlow is a heavy dependency for a companion computer. If startup time or
  memory is a problem, the ONNX detector in `../ml/` is much lighter.

## 6. Tests

`tests/test_tf_ball_detector.py` covers the detection post-processing (box →
pixel mapping, class/score filtering, ordering) and the node's behaviour with a
stubbed model, so it needs neither TensorFlow nor a model file:
`python3 -m pytest tests`. The real TensorFlow loading/inference path has
**not** been exercised against an actual SavedModel here — validate with your
model and the debug image before driving.
