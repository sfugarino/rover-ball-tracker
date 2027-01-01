Develop a ROS2 application to autonomously locate and approach a soccer ball using an Intel Realsense depth camera. The system will integrate with an Ardupilot flight controller to manage rover movement via MAVROS for communication. The rover will first perform a slow, controlled rotation to scan its surroundings for the ball. Upon detecting the ball, it will navigate toward it. If the ball is not found after completing the rotation, the rover will initiate a search within a predefined geofenced rectangular area. The application must ensure safe and efficient navigation while maintaining real-time feedback between the camera, flight controller, and ROS2 node. The routine will be triggered by a rc switch. The switch will send a signal to the autopilot. The autopilot will send a Mavlink message to the application. The application will respond to the message by enabling\disabling navigation.  

**Key Components:**  
1. **Sensor Integration:** Intel Realsense depth camera for ball detection and spatial awareness.  
2. **Control System:** Ardupilot flight controller for rover movement, interfaced via MAVROS. Flight controller will be running ArduRover. 
3. **Search Logic:**  
   - **Rotation Phase:** Slow, systematic rotation to sweep the environment.  
   - **Fallback Search:** If the ball is not detected, the rover will search within a geofenced rectangle.  
4. **Navigation:** ROS2 node to process camera data, compute trajectories, and coordinate with MAVROS for actuation.  

**Requirements:**  
- Real-time ball detection and localization.  
- Safe, obstacle-avoidant movement within the geofenced area.  
- Robust communication between ROS2, MAVROS, and the flight controller.  
- Clear error handling for sensor failures or navigation anomalies.  
- Use Realsense ROS2 package.  
- Create virtual environment.  
- Install appropriate Python packages.  
- Retrieve geofence coordinates from flight controller.  

**Outcome:** A self-contained autonomous system capable of reliably locating and approaching a soccer ball within a defined operational area.

---

## Implementation

### Package: `rover_ball_tracker`

```
Rover2/
├── package.xml                          ROS2 package manifest (ament_python)
├── setup.py / setup.cfg                 Python package install config
├── resource/rover_ball_tracker          ament_index marker
├── requirements.txt                     Pure-Python pip dependencies (tensorflow optional)
├── setup_env.sh                         Venv + RealSense ROS2 wrapper installer
├── assets/logo.svg, logo.png            Project logo (shown in README)
├── config/params.yaml                   All tunable parameters
├── launch/ball_tracker.launch.py        Launches a detector + controller (detector:=hsv|model|tf)
├── tests/                               pytest unit tests (ROS stubbed in conftest.py; no ROS needed)
└── rover_ball_tracker/
    ├── ball_detector_node.py            HSV detector: camera → ball 3D position publisher
    ├── rover_controller_node.py         State machine + MAVROS interface
    ├── ml/                              YOLO/ONNX detector (cv2.dnn) + README
    └── tf_model/                        TensorFlow SavedModel detector + README
```

Run tests with `python3 -m pytest tests` (no ROS2 install required).

### Nodes

**`ball_detector`** — three interchangeable implementations, selected with the `detector` launch argument. All use the node name `ball_detector` and the same topics; run only one at a time.

| `detector:=` | Executable | Method |
|---|---|---|
| `hsv` (default) | `ball_detector` | HSV colour segmentation + contour circularity filter |
| `model` | `ball_detector_model` | YOLOv8/v5 ONNX via `cv2.dnn` (`ml/`), params `model_*`, `ball_class_id` (32) |
| `tf` | `ball_detector_tf` | TF2 object-detection SavedModel (`tf_model/`), params `tf_*` (`tf_class_id` 37, 1-indexed) |

`model` and `tf` subclass `BallDetectorNode` and override only `_detect_ball`, so the depth handling below is shared. Neither has been validated against a real model file.

- Subscribes: `/camera/color/image_raw`, `/camera/aligned_depth_to_color/image_raw`, `/camera/color/camera_info`
- Pairs each RGB frame with the closest-in-time buffered depth frame (rejects if > `max_depth_sync_s`)
- Depth = median of valid pixels in a patch inside the ball (not a single pixel)
- Deprojects pixel centroid to 3D using camera intrinsics
- Publishes: `/ball_tracker/ball_detected` (Bool), `/ball_tracker/ball_position` (PointStamped in camera optical frame), `/ball_tracker/debug_image`

**`rover_controller`** — 8-state machine
- Subscribes: `/ball_tracker/ball_detected`, `/ball_tracker/ball_position`, `/mavros/state`, `/mavros/local_position/pose`
- Publishes: `cmd_vel_topic` (default `/mavros/setpoint_velocity/cmd_vel`; TwistStamped, 10 Hz; the node sets MAVROS `mav_frame: BODY_NED` itself; frame_id is ignored), `/ball_tracker/controller_state`
- Services: `/mavros/param/get_parameters` (geofence fetch), `/mavros/setpoint_velocity/set_parameters` (velocity frame), `/mavros/set_stream_rate` (telemetry rate)

### State Machine

| State | Behaviour | Exit condition |
|---|---|---|
| `IDLE` | Stopped. Fetches geofence from FC on first connection. | `_is_activated()` true + fence ready + `BODY_NED` confirmed + telemetry rate requested + detector publishing |
| `SCANNING` | Rotates at `scan_angular_speed`. | Valid ball → APPROACHING; swept yaw ≥ `scan_rotation_rad` (or `scan_timeout_s` backstop) → GEOFENCE_SEARCH |
| `APPROACHING` | P-control on bearing in `base_link` (FLU): `angular.z = +Kp × atan2(left, forward)`; ball position is first transformed by the camera mount params. Holds still if the ball is not valid. | Distance < `arrived_distance_m` → ARRIVED; no valid ball for `ball_lost_timeout_s` → SCANNING |
| `GEOFENCE_SEARCH` | Lawnmower waypoint path within geofence bounds. | Valid ball → APPROACHING; waypoints exhausted (or none) → NOT_FOUND |
| `ARRIVED` | Stopped. | `_is_activated()` drops → IDLE |
| `NOT_FOUND` | Stopped (latched). | `_is_activated()` drops → IDLE |
| `STALLED` | Stopped (latched). Entered from APPROACHING or GEOFENCE_SEARCH after `stall_timeout_s` of forward command with less than `stall_distance_m` of movement. | `_is_activated()` drops → IDLE |
| `ERROR` | Stopped (latched). | `_is_activated()` drops → IDLE |

Any state: `_is_activated()` false → IDLE + stop immediately.

A ball is "valid" (`_ball_valid()`) only if the detector flag is true AND the last `ball_position` arrived within `ball_position_timeout_s`. APPROACHING also holds still without a fresh local pose.

**ERROR triggers** (checked every control tick while activated): MAVROS `connected` false; `/mavros/state` silent > `mav_state_timeout_s`; local pose missing/stale (> 3× `pose_timeout_s`) during APPROACHING or GEOFENCE_SEARCH; rover outside a circle fence's radius while scanning, approaching or searching; detector silent > `detector_timeout_s` while scanning, approaching or searching. A detector with no model loaded publishes nothing. On node shutdown a zero-velocity setpoint is published.

### Activation via MAVLink

RC switch → ArduRover mode change → MAVLink HEARTBEAT → MAVROS `/mavros/state` → `_is_activated()`.

`_is_activated()` = `state.armed AND state.mode == activation_mode` (default: `"GUIDED"`).

The operator arms and controls the mode via the RC transmitter. The app never arms or sets modes autonomously.

**Mission Planner setup:** Config → Extended Tuning → assign RC switch to toggle between **GUIDED** (activate) and **HOLD** (deactivate).

### Geofence Retrieval

On first activation, one async `get_parameters` request (retried every 2 s until MAVROS has pulled the values):

```
FENCE_ENABLE, FENCE_TYPE (bit 1 = circle), FENCE_RADIUS, FENCE_MARGIN → ±radius as N/S/E/W bounds
```

For a circle fence the lawnmower lanes are clipped to `radius − max(geofence_margin_m, FENCE_MARGIN)` so no waypoint lies outside the circle. Waypoints are local-position offsets (assumes the local origin is near home, where the fence is centred). Rectangle/config fallback bounds are used as-is.

Falls back to `params.yaml` values if: no values within `fence_fetch_timeout_s`, fence disabled, or non-circle fence type. MAVROS must be launched with `namespace:=mavros`.

### MAVROS frame note

MAVROS ignores the `frame_id` of `cmd_vel`; velocities are interpreted in the setpoint_velocity plugin's `mav_frame` (default `LOCAL_NED`). The controller sends body-relative (FLU) commands, so it sets `mav_frame: BODY_NED` through the plugin's `set_parameters` service before driving. The yaw sign convention has been checked by unit test and analysis, **not yet in SITL**.

### RealSense Integration

Uses the ROS2 wrapper (`realsense2_camera`), installed via apt. Camera must be launched separately:

```bash
ros2 launch realsense2_camera rs_launch.py \
  align_depth.enable:=true \
  pointcloud.enable:=true
```

### Environment Setup

```bash
bash setup_env.sh jazzy    # installs realsense2_camera + creates .venv
source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
cd ~/ros2_ws
colcon build --packages-select rover_ball_tracker
source install/setup.bash
ros2 launch rover_ball_tracker ball_tracker.launch.py
```

### Key Parameters (`config/params.yaml`)

| Parameter | Default | Description |
|---|---|---|
| `activation_mode` | `"GUIDED"` | ArduRover mode that activates navigation |
| `scan_angular_speed` | `0.30 rad/s` | Rotation speed during scan |
| `scan_rotation_rad` | `6.60` | Swept yaw (from pose) that ends the scan |
| `scan_timeout_s` | `30.0` | Backstop only; must exceed `scan_rotation_rad / scan_angular_speed` |
| `camera_mount_{x,y}_m`, `camera_mount_{yaw,pitch}_rad` | `0` | Camera offset/yaw/pitch vs `base_link` (FLU; pitch>0 = down, yaw>0 = left) |
| `cmd_vel_topic` | `/mavros/setpoint_velocity/cmd_vel` | Velocity setpoint topic |
| `pose_timeout_s` / `mav_state_timeout_s` / `detector_timeout_s` | `1.0` / `5.0` / `2.0` | Staleness limits for fault detection |
| `geofence_margin_m` | `1.0` | Inset from an FC circle fence for the search path |
| `max_depth_sync_s` | `0.1` | Max RGB/depth stamp difference when pairing frames |
| `approach_speed` | `0.40 m/s` | Forward speed toward ball |
| `approach_kp_yaw` | `0.80` | Bearing → yaw-rate proportional gain |
| `arrived_distance_m` | `0.60` | Stop distance from ball |
| `ball_lost_timeout_s` | `2.0` | Re-scan if ball invisible for this long |
| `ball_position_timeout_s` | `0.5` | Oldest ball position driven on |
| `stall_timeout_s` / `stall_distance_m` | `5.0` / `0.3` | Stall detection |
| `geofence_*_m` | `±10.0` | Fallback bounds (overridden by FC fence) |
| `hsv_lower/upper_1` | White | Primary ball colour range (`hsv` detector) |
| `use_second_range` | `false` | Enable orange ball detection |
| `model_path`, `model_format`, `ball_class_id`, `model_conf_threshold` | `""`, `yolov8`, `32`, `0.40` | `model` detector (see `ml/README.md`) |
| `tf_model_dir`, `tf_class_id`, `tf_score_threshold`, `tf_input_size` | `""`, `37`, `0.40`, `0` | `tf` detector (see `tf_model/README.md`) |
