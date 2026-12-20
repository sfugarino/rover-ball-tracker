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
├── requirements.txt                     Pure-Python pip dependencies
├── setup_env.sh                         Venv + RealSense ROS2 wrapper installer
├── config/params.yaml                   All tunable parameters
├── launch/ball_tracker.launch.py        Launches both nodes
└── rover_ball_tracker/
    ├── ball_detector_node.py            Camera → ball 3D position publisher
    └── rover_controller_node.py         State machine + MAVROS interface
```

### Nodes

**`ball_detector`**
- Subscribes: `/camera/color/image_raw`, `/camera/aligned_depth_to_color/image_raw`, `/camera/color/camera_info`
- Detects ball via HSV colour segmentation + contour circularity filter
- Deprojects pixel centroid to 3D using camera intrinsics
- Publishes: `/ball_tracker/ball_detected` (Bool), `/ball_tracker/ball_position` (PointStamped in camera optical frame), `/ball_tracker/debug_image`

**`rover_controller`** — 5-state machine
- Subscribes: `/ball_tracker/ball_detected`, `/ball_tracker/ball_position`, `/mavros/state`, `/mavros/local_position/pose`
- Publishes: `/mavros/setpoint_velocity/cmd_vel` (TwistStamped, 10 Hz; MAVROS needs `mav_frame: BODY_NED` for body-relative velocity — frame_id is ignored), `/ball_tracker/controller_state`
- Services: `/mavros/param/get` (geofence fetch)

### State Machine

| State | Behaviour | Exit condition |
|---|---|---|
| `IDLE` | Stopped. Fetches geofence from FC on first connection. | `_is_activated()` true + fence ready |
| `SCANNING` | Rotates at `scan_angular_speed`. | Ball detected → APPROACHING; timeout → GEOFENCE_SEARCH |
| `APPROACHING` | P-control on bearing: `angular.z = -Kp × atan2(bx, bz)`. | Distance < `arrived_distance_m` → ARRIVED; ball lost > timeout → SCANNING |
| `GEOFENCE_SEARCH` | Lawnmower waypoint path within geofence bounds. | Ball detected → APPROACHING; waypoints exhausted → IDLE |
| `ARRIVED` | Stopped. | `_is_activated()` drops → IDLE |

Any state: `_is_activated()` false → IDLE + stop immediately.

### Activation via MAVLink

RC switch → ArduRover mode change → MAVLink HEARTBEAT → MAVROS `/mavros/state` → `_is_activated()`.

`_is_activated()` = `state.armed AND state.mode == activation_mode` (default: `"GUIDED"`).

The operator arms and controls the mode via the RC transmitter. The app never arms or sets modes autonomously.

**Mission Planner setup:** Config → Extended Tuning → assign RC switch to toggle between **GUIDED** (activate) and **HOLD** (deactivate).

### Geofence Retrieval

On first MAVROS connection, async param fetch chain:

```
FENCE_ENABLE → FENCE_TYPE (bit 1 = circle) → FENCE_RADIUS → ±radius as N/S/E/W bounds
```

Falls back to `params.yaml` values if: service unavailable, fence disabled, or non-circle fence type.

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
| `camera_mount_*` | `0` | Camera offset/yaw/pitch vs `base_link` (FLU) |
| `approach_speed` | `0.40 m/s` | Forward speed toward ball |
| `approach_kp_yaw` | `0.80` | Bearing → yaw-rate proportional gain |
| `arrived_distance_m` | `0.60` | Stop distance from ball |
| `ball_lost_timeout_s` | `2.0` | Re-scan if ball invisible for this long |
| `geofence_*_m` | `±10.0` | Fallback bounds (overridden by FC fence) |
| `hsv_lower/upper_1` | White | Primary ball colour range |
| `use_second_range` | `false` | Enable orange ball detection |
