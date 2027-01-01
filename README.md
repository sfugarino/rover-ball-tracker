<p align="center">
  <img src="assets/rover.png" alt="The skid-steer rover with its RealSense camera and GPS mast" width="600">
</p>

<p align="center">
  <img src="assets/logo.svg" alt="Rover Ball Tracker" width="420">
</p>

# Rover Ball Tracker

![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros)
![ArduRover](https://img.shields.io/badge/ArduPilot-ArduRover-red)
![MAVROS](https://img.shields.io/badge/MAVLink-MAVROS-blue)
![Intel RealSense](https://img.shields.io/badge/Intel-RealSense-0071C5?logo=intel)
![OpenCV](https://img.shields.io/badge/OpenCV-ball_detection-5C3EE8?logo=opencv)
![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)
![MIT license](https://img.shields.io/badge/License-MIT-green)

**Tags:** `robotics` `ros2` `ardupilot` `ardurover` `mavros` `realsense` `computer-vision` `object-detection` `autonomous-rover` `skid-steer` `soccer-ball-tracking`

Autonomous ROS2 application that locates and approaches a soccer ball using an Intel RealSense depth camera and an ArduRover flight controller via MAVROS.

## Overview

The rover performs a slow rotation scan to search for the ball. If detected, it navigates toward it using real-time depth data. If the ball is not found after a full rotation, the rover executes a lawnmower search pattern within a geofenced rectangular area. The routine is gated by an RC switch that changes the ArduRover flight mode, which is relayed to this application as a MAVLink message via MAVROS.

## Hardware Requirements

| Component | Details |
|---|---|
| Companion computer | Any Linux SBC running ROS2 (e.g. Raspberry Pi 5, Jetson Orin) |
| Camera | Intel RealSense D4xx series (D435i recommended) |
| Flight controller | ArduRover (any board supported by ArduPilot) |
| RC transmitter | Any MAVLink-compatible RC system with a spare 2-position switch |

See the [hardware diagram](docs/hardware.md) for how the parts connect.

## Software Requirements

- Ubuntu 22.04 (ROS2 humble) or Ubuntu 24.04 (ROS2 Jazzy)
- [MAVROS](https://github.com/mavlink/mavros) (`ros-<distro>-mavros`)
- [Intel RealSense ROS2 wrapper](https://github.com/IntelRealSense/realsense-ros) (installed by `setup_env.sh`)

## Repository Structure

```
rover_ball_tracker/
├── package.xml
├── setup.py / setup.cfg
├── requirements.txt                  Pure-Python pip dependencies
├── setup_env.sh                      One-shot environment installer
├── config/
│   └── params.yaml                   All tunable parameters
├── launch/
│   └── ball_tracker.launch.py
└── rover_ball_tracker/
    ├── ball_detector_node.py         RealSense → ball 3D position (HSV colour detector)
    ├── rover_controller_node.py      State machine + MAVROS interface
    ├── ml/                           YOLO/ONNX model detector (+ README)
    └── tf_model/                     TensorFlow model detector (+ README)
```

## Installation

### 1. Install MAVROS

```bash
sudo apt install ros-<distro>-mavros ros-<distro>-mavros-extras
sudo /opt/ros/<distro>/lib/mavros/install_geographiclib_datasets.sh
```

### 2. Run the environment setup script

This installs the RealSense ROS2 wrapper via apt, sets up udev rules, creates a Python virtual environment, and installs pip dependencies.

```bash
cd ~/path/to/Rover2
bash setup_env.sh jazzy    # or: iron, humble
```

### 3. Build the package

```bash
source /opt/ros/jazzy/setup.bash
source .venv/bin/activate

mkdir -p ~/ros2_ws/src
ln -s ~/path/to/Rover2 ~/ros2_ws/src/rover_ball_tracker
cd ~/ros2_ws
colcon build --packages-select rover_ball_tracker
source install/setup.bash
```

## ArduRover Configuration

### Velocity frame

The app sends body-relative velocities. MAVROS defaults to `LOCAL_NED`, which would read "forward" as East, so the controller sets `mav_frame: BODY_NED` on `/mavros/setpoint_velocity` when activated. It does not move until MAVROS confirms. The change stays in effect after the app exits.

The rover also does not start until the ball detector is publishing. After a search that finds nothing, a stall, or a fault, switch to HOLD and back to GUIDED to try again.

### RC switch → flight mode

In **Mission Planner** → Config → Extended Tuning, assign your spare RC switch channel to toggle between:

| Switch position | ArduRover mode | App behaviour |
|---|---|---|
| Low | HOLD | Deactivated — rover stops |
| High | GUIDED | Activated — ball tracking runs |

The app never arms the rover or changes modes autonomously. The operator is always in control.

### Geofence

Set up a **circle fence** in Mission Planner (Config → GeoFence). The app reads `FENCE_ENABLE`, `FENCE_TYPE`, and `FENCE_RADIUS` from the flight controller at startup via MAVROS and uses the radius as the search boundary. The search stays inside the larger of `geofence_margin_m` and the autopilot's `FENCE_MARGIN`. If no fence is configured on the FC, the fallback bounds in `config/params.yaml` are used.

## Running

Open three terminals:

**Terminal 1 — MAVROS**
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch mavros apm.launch namespace:=mavros fcu_url:=/dev/ttyTHS1:921600
```

This is for a Jetson Orin Nano wired to the Cube by UART. The device name depends on the JetPack version and pins used. The baud rate must match the Cube port's `SERIALx_BAUD` (`921`), with `SERIALx_PROTOCOL = 2`. If the port is busy or garbled, run `sudo systemctl disable --now nvgetty`, and make sure your user is in the `dialout` group.

`namespace:=mavros` is required: without it MAVROS publishes `/state` rather than `/mavros/state`, and the app never activates. The app requests 10 Hz telemetry itself (`telemetry_rate_hz`) when activated.

**Terminal 2 — RealSense camera**
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch realsense2_camera rs_launch.py \
  align_depth.enable:=true \
  pointcloud.enable:=true
```

**Terminal 3 — Ball tracker**
```bash
source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
source ~/ros2_ws/install/setup.bash
ros2 launch rover_ball_tracker ball_tracker.launch.py
```

To use a custom parameter file:
```bash
ros2 launch rover_ball_tracker ball_tracker.launch.py \
  params_file:=/path/to/my_params.yaml
```

To choose the ball detector (see [Detector Options](#detector-options)):
```bash
ros2 launch rover_ball_tracker ball_tracker.launch.py detector:=hsv     # default
ros2 launch rover_ball_tracker ball_tracker.launch.py detector:=model   # YOLO / ONNX
ros2 launch rover_ball_tracker ball_tracker.launch.py detector:=tf      # TensorFlow
```

## Simulation (SITL)

With ArduPilot built in `~/ardupilot`, start a simulated skid-steer rover with a 22 m circle fence:

```bash
sim/start.sh
ros2 launch mavros apm.launch namespace:=mavros fcu_url:=tcp://127.0.0.1:5760   # second terminal
```

Fence settings are in `sim/fence.parm`. The simulator has no camera, so publish `/ball_tracker/ball_detected` yourself to stand in for the detector.

## ROS2 Interface

### Topics

| Topic | Type | Direction | Description |
|---|---|---|---|
| `/camera/color/image_raw` | `sensor_msgs/Image` | In | RealSense RGB stream |
| `/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/Image` | In | Aligned depth stream |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | In | Camera intrinsics |
| `/mavros/state` | `mavros_msgs/State` | In | ArduRover mode + armed status |
| `/mavros/local_position/pose` | `geometry_msgs/PoseStamped` | In | Rover position + heading (ENU) |
| `/mavros/setpoint_velocity/cmd_vel` | `geometry_msgs/TwistStamped` | Out | Velocity commands (10 Hz) |
| `/ball_tracker/ball_detected` | `std_msgs/Bool` | Internal | Detection flag |
| `/ball_tracker/ball_position` | `geometry_msgs/PointStamped` | Internal | Ball 3D position (camera frame) |
| `/ball_tracker/controller_state` | `std_msgs/String` | Out | Current state machine state |
| `/ball_tracker/debug_image` | `sensor_msgs/Image` | Out | Annotated camera feed |

### Services used

| Service | Type | Purpose |
|---|---|---|
| `/mavros/param/get_parameters` | `rcl_interfaces/GetParameters` | Read the FC geofence on first activation |
| `/mavros/set_stream_rate` | `mavros_msgs/StreamRate` | Request faster telemetry |
| `/mavros/setpoint_velocity/set_parameters` | `rcl_interfaces/SetParameters` | Set `mav_frame: BODY_NED` |

## State Machine

```
         RC switch HIGH (GUIDED + armed)
                  │
         ┌────────▼────────┐
         │      IDLE       │◄──────────────────────────────┐
         │  fetch geofence │                               │
         └────────┬────────┘                               │
                  │ fence ready                            │
         ┌────────▼────────┐  timeout                      │
         │    SCANNING     ├──────────────────────────┐    │
         │  slow rotation  │                          │    │
         └────────┬────────┘                          │    │
                  │ ball detected          ┌───────────▼────┴───┐
         ┌────────▼────────┐               │  GEOFENCE_SEARCH   │
         │   APPROACHING   │◄──────────────┤  lawnmower path    │
         │  P-control yaw  │  ball found   └────────────────────┘
         └────────┬────────┘
                  │ distance < threshold
         ┌────────▼────────┐
         │    ARRIVED      │
         │    stopped      │
         └─────────────────┘

  Search finished without finding the ball → NOT_FOUND (stopped)
  Fault (e.g. detector silent or outside the fence while moving) → ERROR (stopped)
  Driving forward but not moving → STALLED (stopped)
  Any state: RC switch LOW (mode ≠ GUIDED or disarmed) → IDLE + stop
```

## Detector Options

Three interchangeable detectors are available. All run as the node `ball_detector`
and publish the same topics, so the rover controller is unaffected by the choice.
Select one with the `detector` launch argument. **Run only one at a time.**

| `detector:=` | Method | Extra dependency | Model needed | Docs |
|---|---|---|---|---|
| `hsv` (default) | HSV colour threshold + circularity filter | none | no | [Ball Detection Tuning](#ball-detection-tuning) |
| `model` | YOLOv8/YOLOv5 ONNX via OpenCV `cv2.dnn` | none (uses OpenCV) | `.onnx` file | [rover_ball_tracker/ml/README.md](rover_ball_tracker/ml/README.md) |
| `tf` | TensorFlow 2 object-detection SavedModel | `pip install tensorflow` | SavedModel dir | [rover_ball_tracker/tf_model/README.md](rover_ball_tracker/tf_model/README.md) |

- **`hsv`** is fast and needs no setup, but is sensitive to lighting, glare and
  white backgrounds. Best for a quick start or a distinctly coloured ball.
- **`model`** is far more robust to lighting and backgrounds and is light on
  dependencies. Set `model_path` in `config/params.yaml`.
- **`tf`** suits an existing TensorFlow model or the TF Object Detection API
  workflow, at the cost of a heavy install. Set `tf_model_dir` in
  `config/params.yaml`.

The `model` and `tf` detectors reuse the HSV detector's depth handling and the
common parameters (`min/max_ball_radius_px`, `min/max_depth_m`,
`max_depth_sync_s`, `publish_debug_image`); the `hsv_*` and `min_circularity`
parameters are ignored by them. Note the default ball class differs: YOLO
`ball_class_id: 32` (0-indexed) vs TensorFlow `tf_class_id: 37` (1-indexed).
Neither model detector has been validated against a real model file yet — check
`/ball_tracker/debug_image` before driving.

## Ball Detection Tuning

The default `hsv` detector uses HSV colour thresholding. Adjust ranges in `config/params.yaml`:

```yaml
# White ball (default)
hsv_lower_1: [0, 0, 180]
hsv_upper_1: [180, 40, 255]

# Orange training ball (enable with use_second_range: true)
hsv_lower_2: [8, 120, 100]
hsv_upper_2: [25, 255, 255]
use_second_range: false
```

View the annotated detection feed to verify thresholds:
```bash
ros2 run rqt_image_view rqt_image_view /ball_tracker/debug_image
```

## Key Parameters

| Parameter | Default | Description |
|---|---|---|
| `activation_mode` | `GUIDED` | ArduRover mode that activates tracking |
| `scan_angular_speed` | `0.30 rad/s` | Rotation speed during scan phase |
| `scan_rotation_rad` | `6.60` | Yaw swept (measured from pose) that completes the scan |
| `scan_timeout_s` | `30.0 s` | Backstop if the rotation can't be measured; must exceed `scan_rotation_rad / scan_angular_speed` |
| `camera_mount_{x,y}_m`, `camera_mount_{yaw,pitch}_rad` | `0` | Camera pose relative to `base_link` (FLU) |
| `geofence_margin_m` | `1.0 m` | Inset from an FC circle fence for the search path |
| `approach_speed` | `0.40 m/s` | Forward speed toward ball |
| `approach_kp_yaw` | `0.80` | Bearing-to-yaw-rate proportional gain |
| `arrived_distance_m` | `0.60 m` | Distance at which rover stops |
| `ball_lost_timeout_s` | `2.0 s` | Re-scan if ball not seen for this long |
| `ball_position_timeout_s` | `0.5 s` | Oldest ball position the rover will drive on |
| `stall_timeout_s` / `stall_distance_m` | `5.0 s` / `0.3 m` | Stop as `STALLED` if driving forward without moving |
| `geofence_north/south/east/west_m` | `±10.0 m` | Fallback geofence bounds |
| `geofence_lane_spacing_m` | `2.0 m` | Lane width for lawnmower search |
| `max_linear_speed` | `0.80 m/s` | Hard cap on all forward commands |
| `max_angular_speed` | `0.80 rad/s` | Hard cap on all yaw-rate commands |

Full parameter reference: [`config/params.yaml`](config/params.yaml)
