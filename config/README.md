# Configuration

[`params.yaml`](params.yaml) holds the parameters for the two nodes, `ball_detector` and `rover_controller`. The defaults below are the values in that file.

- [Using the file](#using-the-file)
- [Ball detector](#ball-detector): [camera](#camera-topics), [colour](#colour-hsv-detector-only), [size and depth](#size-and-depth), [YOLO](#yolo-model-detectormodel-only), [TensorFlow](#tensorflow-model-detectortf-only)
- [Rover controller](#rover-controller): [activation](#activation), [scan](#scan), [approach](#approach), [stall](#stall-detection), [geofence](#geofence-and-search), [camera mounting](#camera-mounting), [output](#output-and-telemetry), [faults](#fault-detection), [limits](#speed-limits)

## Using the file

The launch file reads the **installed** copy of `params.yaml`. After editing it, rebuild:

```bash
colcon build --packages-select rover_ball_tracker
```

Or pass a file directly, with no rebuild:

```bash
ros2 launch rover_ball_tracker ball_tracker.launch.py params_file:=/path/to/params.yaml
```

Number types matter. A parameter with a decimal default must be written with a decimal point (`1.0`, not `1`), and a whole-number parameter without one, or the node fails to start.

Most values can also be changed while running, which helps when tuning:

```bash
ros2 param set /ball_detector min_circularity 0.7
ros2 param set /rover_controller approach_speed 0.3
```

The camera topics, `cmd_vel_topic`, `cmd_vel_rate_hz` and model loading (`model_path`, `model_use_cuda`, `tf_model_dir`) are only read at startup. The fallback geofence is read once, and `telemetry_rate_hz` is sent to the autopilot on each activation.

## Ball detector

Select the detector with the launch argument `detector:=hsv` (default), `model` or `tf`.

### Camera topics

| Parameter | Default | Description |
|---|---|---|
| `image_topic` | `/camera/color/image_raw` | Colour image. Each frame triggers one detection |
| `depth_topic` | `/camera/aligned_depth_to_color/image_raw` | Depth image, aligned to the colour image |
| `camera_info_topic` | `/camera/color/camera_info` | Camera intrinsics, read once. Nothing is detected until they arrive |

### Colour (HSV detector only)

Values are `[hue, saturation, value]` on the OpenCV scale: hue 0–180, saturation and value 0–255. A pixel matches if all three are between the lower and upper bound.

| Parameter | Default | Description |
|---|---|---|
| `hsv_lower_1` | `[0, 0, 180]` | Lower bound of the first colour range (white) |
| `hsv_upper_1` | `[180, 40, 255]` | Upper bound of the first colour range |
| `use_second_range` | `false` | Also match the second range |
| `hsv_lower_2` | `[8, 120, 100]` | Lower bound of the second range (orange) |
| `hsv_upper_2` | `[25, 255, 255]` | Upper bound of the second range |
| `min_circularity` | `0.65` | How round a blob must be: 4π × area / perimeter². A perfect circle is 1.0. Raise it to reject odd shapes, lower it if a partly hidden ball is missed |

If the ball is white and walls, lines or sky are picked up instead, lower the upper saturation or raise the lower value of the first range, and check `/ball_tracker/debug_image`.

### Size and depth

These apply to all three detectors.

| Parameter | Default | Description |
|---|---|---|
| `min_ball_radius_px` | `15` | Smallest ball radius accepted, in pixels. Lower it to see the ball farther away, at the cost of more false detections |
| `max_ball_radius_px` | `200` | Largest ball radius accepted, in pixels |
| `min_depth_m` | `0.3` | Depth readings closer than this are ignored |
| `max_depth_m` | `8.0` | Depth readings farther than this are ignored, so this limits how far away the rover can act on the ball |
| `max_depth_sync_s` | `0.1` | Largest time gap between a colour frame and the depth frame paired with it |
| `min_valid_depth_fraction` | `0.2` | Share of the sampled patch in the middle of the ball that must have usable depth. The ball's distance is the median of those readings |
| `publish_debug_image` | `true` | Publish the annotated image on `/ball_tracker/debug_image`. Turn off to save CPU |

A ball can be detected but have no position, for example when it is out of the depth range. The rover does not drive towards it in that case.

### YOLO model (`detector:=model` only)

See the [model detector README](../rover_ball_tracker/ml/README.md).

| Parameter | Default | Description |
|---|---|---|
| `model_path` | `""` | Path to the `.onnx` file. **Required.** If empty, the node publishes nothing and the rover does not start |
| `model_format` | `yolov8` | Output layout of the model: `yolov8` or `yolov5` |
| `model_input_size` | `640` | Width and height of the network input, in pixels. Must match the exported model |
| `ball_class_id` | `32` | Class to track, counted from 0. `32` is "sports ball" in COCO; `-1` accepts any class |
| `model_conf_threshold` | `0.40` | Minimum confidence. Lower finds more, with more false detections |
| `model_nms_threshold` | `0.45` | Overlap above which two boxes are treated as the same object |
| `model_use_cuda` | `false` | Run on an NVIDIA GPU. Needs OpenCV built with CUDA |

### TensorFlow model (`detector:=tf` only)

See the [TensorFlow detector README](../rover_ball_tracker/tf_model/README.md).

| Parameter | Default | Description |
|---|---|---|
| `tf_model_dir` | `""` | TensorFlow 2 SavedModel folder. **Required.** If empty, the node publishes nothing and the rover does not start |
| `tf_class_id` | `37` | Class to track, counted from 1. `37` is "sports ball" in COCO; `-1` accepts any class |
| `tf_score_threshold` | `0.40` | Minimum detection score |
| `tf_input_size` | `0` | `0` feeds the camera frame as it is. A larger number first resizes it to a square of that size |

## Rover controller

### Activation

| Parameter | Default | Description |
|---|---|---|
| `activation_mode` | `GUIDED` | Autopilot flight mode that starts the app. The rover must also be armed. Leaving this mode or disarming stops it |

### Scan

The first thing the rover does is turn on the spot and look for the ball.

| Parameter | Default | Description |
|---|---|---|
| `scan_angular_speed` | `0.30` | Turn rate, rad/s. Keep it slow enough for the detector to keep up |
| `scan_rotation_rad` | `6.60` | How far to turn before giving up and searching, in radians, measured from the heading. The default is a full turn plus about 5% |
| `scan_timeout_s` | `30.0` | Backstop in case the turn cannot be completed. Must be longer than `scan_rotation_rad / scan_angular_speed` (22 s by default) |

### Approach

| Parameter | Default | Description |
|---|---|---|
| `approach_speed` | `0.40` | Forward speed towards the ball, m/s |
| `approach_kp_yaw` | `0.80` | Steering gain: turn rate = gain × angle to the ball. Raise it if the rover turns too slowly, lower it if it weaves |
| `arrived_distance_m` | `0.60` | The rover stops when the ball is closer than this, measured flat along the ground from the rover's centre (`base_link`). Keep it comfortably above `min_depth_m` plus the camera's forward offset, or the ball's depth is lost before arrival |
| `ball_position_timeout_s` | `0.5` | Oldest ball position the rover will drive on. Raise it if the detector runs below 2 frames a second |
| `ball_lost_timeout_s` | `2.0` | While approaching, the rover waits without moving when it loses the ball, and scans again after this long |

### Stall detection

| Parameter | Default | Description |
|---|---|---|
| `stall_timeout_s` | `5.0` | If the rover is told to drive forward for this long... |
| `stall_distance_m` | `0.3` | ...and moves less than this, it stops in the `STALLED` state |

Turning on the spot does not count, and neither does a forward command below 0.1 m/s.

### Geofence and search

The rover reads a **circle** fence from the autopilot (`FENCE_ENABLE`, `FENCE_TYPE`, `FENCE_RADIUS`, `FENCE_MARGIN`) and searches inside it. If the scan finds nothing, it drives back and forth in parallel lanes.

| Parameter | Default | Description |
|---|---|---|
| `fence_fetch_timeout_s` | `30.0` | How long to wait for the autopilot's fence before using the fallback below |
| `geofence_north_m` | `10.0` | Fallback search area: northern edge |
| `geofence_south_m` | `-10.0` | Southern edge (negative) |
| `geofence_east_m` | `10.0` | Eastern edge |
| `geofence_west_m` | `-10.0` | Western edge (negative) |
| `geofence_margin_m` | `1.0` | How far inside a circle fence the search path stays. The autopilot's `FENCE_MARGIN` is used instead if it is larger |
| `geofence_lane_spacing_m` | `2.0` | Distance between lanes. Smaller covers the area more closely but takes longer |
| `geofence_waypoint_speed` | `0.50` | Forward speed while searching, m/s. The rover slows down while turning |
| `geofence_wp_accept_radius_m` | `1.0` | A waypoint counts as reached within this distance |

The four fallback edges are distances in metres from the local position origin (normally near where the rover started). They are used only when there is no active circle fence or it cannot be read. Polygon fences are not supported.

> With the fallback area, the app does not check whether the rover has left it, and `geofence_margin_m` is not applied. Set a circle fence on the autopilot for real driving.

### Camera mounting

Where the camera sits relative to the rover's centre. Measure these on your rover: the defaults assume a level camera at the centre, facing straight ahead.

| Parameter | Default | Description |
|---|---|---|
| `camera_mount_x_m` | `0.0` | Distance forward of centre, m |
| `camera_mount_y_m` | `0.0` | Distance left of centre, m (negative for right) |
| `camera_mount_yaw_rad` | `0.0` | Angle turned to the left, radians |
| `camera_mount_pitch_rad` | `0.0` | Angle tilted down, radians |

### Output and telemetry

| Parameter | Default | Description |
|---|---|---|
| `cmd_vel_topic` | `/mavros/setpoint_velocity/cmd_vel` | Where velocity commands are published |
| `cmd_vel_rate_hz` | `10.0` | How often the controller runs and sends a command. Keep it well above 2 Hz |
| `telemetry_rate_hz` | `10` | Telemetry rate requested from the autopilot, including position |

### Fault detection

A fault puts the rover in the `ERROR` state and stops it. Switch out of the activation mode and back to try again.

| Parameter | Default | Description |
|---|---|---|
| `detector_timeout_s` | `2.0` | Fault if the detector is silent this long while the rover is moving. Must be longer than one frame's processing time |
| `pose_timeout_s` | `1.0` | A position older than this is not used: the rover stops driving and waits, though the scan carries on by timing the turn. While approaching or searching, no position for three times this long is a fault |
| `mav_state_timeout_s` | `5.0` | Fault if `/mavros/state` is silent this long |

Losing the connection to the autopilot, or being outside a circle fence while moving, is also a fault.

### Speed limits

Every command is limited to these, whatever the other settings say.

| Parameter | Default | Description |
|---|---|---|
| `max_linear_speed` | `0.80` | Maximum forward speed, m/s |
| `max_angular_speed` | `0.80` | Maximum turn rate, rad/s |
