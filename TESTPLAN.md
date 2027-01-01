# Test Plan — Rover Ball Tracker

## Scope

This plan covers verification of the `rover_ball_tracker` ROS2 package across four levels: unit, integration, hardware-in-the-loop (HIL), and field. Tests are ordered from least to most infrastructure required. All tests must pass before field deployment.

The package has three interchangeable ball detectors (`detector:=hsv|model|tf`) sharing one controller. Detector-independent tests (controller, depth handling) need running only once; detector-specific tests (sections 1.9–1.10, I1.6–I1.9, F1.6–F1.7) must be repeated for each detector you intend to deploy.

**Status (unit level):** `python3 -m pytest tests/` — 80 tests, all passing, ROS stubbed. The model-based detectors' real inference path (`cv2.dnn` ONNX, TensorFlow SavedModel) and the MAVROS body-frame sign convention have **not** yet been verified; tests I1.6–I1.9, H3.5–H3.6 and F1.6–F1.7 exist to close those gaps.

---

## Test Environment

| Level | Infrastructure needed |
|---|---|
| Unit | Python 3, pytest, OpenCV, numpy — no ROS2, TensorFlow or model files required |
| Integration | ROS2 + MAVROS running, camera optional (bag files accepted) |
| HIL | Full stack: ROS2, MAVROS, SITL (ArduRover), RealSense or bag; a model file for `model`/`tf` detector tests |
| Field | Physical rover, RC transmitter, soccer ball, geofenced area |

---

## 1. Unit Tests

### 1.1 Ball Detection — `_detect_ball()`

**File:** `rover_ball_tracker/ball_detector_node.py` → `BallDetectorNode._detect_ball()`

| ID | Test | Input | Expected output | Pass criteria |
|---|---|---|---|---|
| U1.1 | White ball on dark background | Synthetic BGR image: white filled circle (r=40px) on black | `detected=True`, centroid within 5 px of known centre | Passes |
| U1.2 | Orange ball, second range enabled | Orange circle, `use_second_range=True` | `detected=True` | Passes |
| U1.3 | No ball present | Uniform grey image | `detected=False` | Passes |
| U1.4 | Ball too small | Circle r=5px (below `min_ball_radius_px=15`) | `detected=False` | Passes |
| U1.5 | Ball too large | Circle r=250px (above `max_ball_radius_px=200`) | `detected=False` | Passes |
| U1.6 | Non-circular white blob | White rectangle | `detected=False` (circularity < 0.65) | Passes |
| U1.7 | Multiple white circles | Two equal circles | Returns the larger one (largest area wins) | Passes |
| U1.8 | Ball at image edge | Circle centroid at (5, 5) | Detected if radius fits within bounds | Passes |

**How to run:**
```bash
cd Rover2
python3 -m pytest tests/test_ball_detector.py -v
```

---

### 1.2 Geofence Waypoint Generation — `_init_geofence_waypoints()`

**File:** `rover_ball_tracker/rover_controller_node.py`

| ID | Test | Input | Expected output | Pass criteria |
|---|---|---|---|---|
| U2.1 | Standard 20×20 m area, 2 m spacing | N=10, S=-10, E=10, W=-10, spacing=2 | 22 waypoints, alternating east/west lanes | Count and pattern correct |
| U2.2 | Asymmetric area | N=5, S=-15, E=8, W=-2, spacing=2 | First waypoint at (W, S), last at edge of N | Correct lawnmower order |
| U2.3 | Lane spacing equals height | N=2, S=-2, E=5, W=-5, spacing=4 | 4 waypoints (2 lanes) | No off-by-one beyond N bound |
| U2.4 | Fence bounds from FC (no radius) | `_fence_bounds = {'north':15,'south':-15,'east':15,'west':-15}` | Waypoints use FC-derived bounds, not params | `_fence_bounds` takes priority |
| U2.5 | Circle fence clipping | `_fence_radius_m=10`, `geofence_margin_m=1` | Every waypoint satisfies `hypot(x,y) ≤ 9` | Passes (`TestCircleFence`) |
| U2.6 | Margin ≥ radius | `_fence_radius_m=0.5`, margin=1 | No waypoints | Empty list |
| U2.7 | Rover outside circle during search | pose at 8 m, radius 5 m | State → ERROR, stopped | Passes |

---

### 1.2b Approach, Camera Mount, Scan, Faults, Shutdown

**File:** `tests/test_rover_controller.py` (`TestApproach`, `TestScan`, `TestFaults`, `TestShutdownStop`)

| ID | Test | Expected |
|---|---|---|
| U2.8 | Ball on right (`x>0`) / left (`x<0`) | `angular.z` negative / positive (FLU: +z = left); `linear.x > 0` |
| U2.9 | `camera_mount_yaw_rad=0.5`, ball dead ahead of camera | Bearing in body frame = 0.5 rad |
| U2.10 | `camera_mount_pitch_rad=30°`, ball at z=2 m | Forward distance = 2·cos 30° |
| U2.11 | `camera_mount_x_m/y_m` offsets | Added to body-frame (forward, left) |
| U2.12 | Position older than `ball_lost_timeout_s` | `_ball_valid()` false |
| U2.13 | `ball_detected=True` but no position ever received | Stops; stays APPROACHING during grace; → SCANNING after timeout (no stall) |
| U2.14 | Position within `arrived_distance_m` | → ARRIVED |
| U2.15 | Scan sweeps `scan_rotation_rad` of pose yaw in far less than `scan_timeout_s` | → GEOFENCE_SEARCH; swept angle ≥ 2π |
| U2.16 | No pose available | Open-loop angle integration; `scan_timeout_s` backstop ends scan |
| U2.17 | Default `scan_timeout_s` | > `scan_rotation_rad / scan_angular_speed` |
| U2.18 | `connected=False` while activated | → ERROR; `cmd_vel` zero |
| U2.19 | Stale pose (> 3× `pose_timeout_s`) during GEOFENCE_SEARCH | → ERROR |
| U2.20 | Search waypoints exhausted or empty, still activated | → NOT_FOUND and stays there |
| U2.21 | No detector message yet | Stays IDLE, zero velocity |
| U2.22 | Detector silent > `detector_timeout_s` while moving | → ERROR |
| U2.23 | `mav_frame` not yet accepted, rejected or unanswered | Stays IDLE; request retried |
| U2.26 | Telemetry rate not yet requested or unanswered | Stays IDLE; request retried |
| U2.27 | Outside the circle fence while scanning, approaching or searching | → ERROR |
| U2.28 | Forward command for `stall_timeout_s` without movement | → STALLED and stays there |
| U2.29 | Turning on the spot, or slow but steady progress | No stall |
| U2.30 | Ball position older than `ball_position_timeout_s`, or no local pose, while APPROACHING | Zero velocity |
| U2.24 | Mode changes to HOLD while in ERROR | → IDLE |
| U2.25 | Node `main()` exits | Final zero-velocity setpoint published |

---

### 1.3 Angle Utilities — `_wrap_angle()`

| ID | Test | Input | Expected output |
|---|---|---|---|
| U3.1 | No wrap needed | 1.0 rad | 1.0 rad |
| U3.2 | Wrap positive overflow | π + 0.1 | -(π - 0.1) |
| U3.3 | Wrap negative overflow | -(π + 0.1) | π - 0.1 |
| U3.4 | Zero | 0.0 | 0.0 |
| U3.5 | Exactly π | π | π |

---

### 1.4 Activation Logic — `_is_activated()`

| ID | Test | `state.mode` | `state.armed` | Expected |
|---|---|---|---|---|
| U4.1 | Nominal activation | GUIDED | True | `True` |
| U4.2 | Wrong mode | HOLD | True | `False` |
| U4.3 | Correct mode, disarmed | GUIDED | False | `False` |
| U4.4 | No state yet | — | — (`None`) | `False` |
| U4.5 | Custom activation_mode param | AUTO | True (param=AUTO) | `True` |

---

### 1.5 3D Deprojection — `_publish_3d_position()`

| ID | Test | Input | Expected 3D output |
|---|---|---|---|
| U5.1 | Ball at image centre, 2 m depth | cx=320, cy=240, depth=2000 mm, fx=fy=615, cx0=320, cy0=240 | x≈0, y≈0, z=2.0 m |
| U5.2 | Ball left of centre | cx=220, depth=1000 mm | x < 0, z=1.0 m |
| U5.3 | Depth below min (0.3 m) | depth=100 mm | No point published |
| U5.4 | Depth above max (8.0 m) | depth=9000 mm | No point published |
| U5.5 | Depth = 0 (invalid) | depth=0 | No point published |
| U5.6 | Invalid (0) pixel exactly at ball centre | Rest of patch = 2000 mm | Median depth = 2.0 m (still published) |
| U5.7 | Near-range speckles inside patch | A few pixels = 500 mm, rest 2000 mm | Median rejects outliers → 2.0 m |
| U5.8 | Ball centre outside image bounds | cx,cy = 9999 | Clamped; no exception |
| U5.9 | Depth image smaller than RGB | Depth 320×240, RGB 640×480 | Coordinates scaled; correct depth read |

---

### 1.6 RGB/Depth Pairing — `_match_depth()`

**File:** `tests/test_ball_detector.py` (`TestDepthPairing`)

| ID | Test | Expected |
|---|---|---|
| U6.1 | Depth buffer stamps 10.00 / 10.03 / 10.06, RGB at 10.04 | Returns 10.03 frame |
| U6.2 | Nearest depth > `max_depth_sync_s` away | `None` (no 3D position published) |
| U6.3 | No depth received yet | `None` |

---

### 1.9 Model Detector (YOLO/ONNX) — pre/post-processing

**File:** `tests/test_model_ball_detector.py` (synthetic tensors; no model file)

| ID | Test | Expected |
|---|---|---|
| U9.1 | `letterbox()` 640×480 → 640, and → 320 | Correct scale and padding |
| U9.2 | YOLOv8 `(1,4+nc,N)` decode, scale/pad mapped back | Centre/radius in original-image pixels |
| U9.3 | YOLOv5 `(1,N,5+nc)` decode (objectness × class) | Correct detection |
| U9.4 | Wrong class / confidence below threshold | Filtered; `class_id=-1` accepts any class |
| U9.5 | Overlapping duplicates | NMS keeps best; results sorted by confidence |
| U9.6 | `ball_class_id` ≥ model class count; unknown `model_format` | `ValueError` |
| U9.7 | Empty `model_path` | Error logged; nothing published, so the controller stays in IDLE |
| U9.8 | Non-existent `model_path` | `FileNotFoundError` at load |
| U9.9 | Detection outside `min/max_ball_radius_px` | Skipped; falls through to next-best valid detection |

---

### 1.10 TensorFlow Detector — post-processing

**File:** `tests/test_tf_ball_detector.py` (stubbed model; TensorFlow not required)

| ID | Test | Expected |
|---|---|---|
| U10.1 | Normalised `[ymin,xmin,ymax,xmax]` → pixel centre/radius | Correct for 640×480 |
| U10.2 | Class 37 filter, score threshold, ordering | Only matching, sorted best first |
| U10.3 | `tf_class_id=-1`; empty detections | Any class accepted; empty list |
| U10.4 | Empty `tf_model_dir`; non-existent directory | No ball + error logged; `FileNotFoundError` |
| U10.5 | Frame passed to model | RGB (not BGR); resized to square when `tf_input_size>0` |
| U10.6 | Radius limits | Out-of-range detections ignored |

---

## 2. Integration Tests

Run with ROS2 active. Use `ros2 bag` recordings or mock publishers to supply inputs.

### 2.1 Ball Detector Node — Topic I/O

| ID | Procedure | Expected |
|---|---|---|
| I1.1 | Publish a synthetic RGB image with a white ball + matching depth; subscribe to `/ball_tracker/ball_detected` | `Bool(data=True)` received within 200 ms |
| I1.2 | Publish image with no ball | `Bool(data=False)` received; no `/ball_tracker/ball_position` message published |
| I1.3 | Publish image before `/camera/color/camera_info` is received | No output published; no crash |
| I1.4 | Publish only RGB, no depth | `ball_detected` published; `ball_position` not published |
| I1.5 | Verify debug image published when `publish_debug_image: true` | Image on `/ball_tracker/debug_image` at same rate as input |
| I1.6 | Launch with `detector:=hsv`, then `model`, then `tf` | Exactly one `ball_detector` node each time; correct executable; same topics published |
| I1.7 | `detector:=model` with a real exported `.onnx` (default `ball_class_id=32`) and an image/bag containing a ball | `ball_detected=True`; centroid within 10 px of the ball; first-frame latency logged |
| I1.8 | `detector:=tf` with a real SavedModel (default `tf_class_id=37`) | Model loads and warms up; ball detected as I1.7; clear error if TensorFlow not installed |
| I1.9 | `detector:=model`/`tf` with empty or bad model path | Empty: error logged, no detections, node stays up. Bad path: node exits with `FileNotFoundError` |
| I1.10 | Publish depth with timestamps > `max_depth_sync_s` from RGB | `ball_detected` published; `ball_position` not published |

---

### 2.2 Rover Controller — State Transitions

Use mock publishers for `/mavros/state`, `/ball_tracker/ball_detected`, `/ball_tracker/ball_position`, and `/mavros/local_position/pose`. Mock the `/mavros/param/get_parameters` service and `/mavros/setpoint_velocity/set_parameters`, and keep publishing `ball_detected` (True or False) at frame rate, or the controller will not start or will enter ERROR.

| ID | Procedure | Expected state sequence |
|---|---|---|
| I2.1 | Publish `state.mode=GUIDED, armed=True`; mock param service returns `FENCE_ENABLE=0` | IDLE → (fence fallback) → SCANNING |
| I2.2 | While SCANNING, publish `ball_detected=True` + valid position | SCANNING → APPROACHING |
| I2.3 | While APPROACHING, publish position at `z=0.5 m` (< `arrived_distance_m=0.6`) | APPROACHING → ARRIVED |
| I2.4 | While APPROACHING, stop publishing `ball_detected=True` (or stop publishing `ball_position`) for > 2 s | APPROACHING → SCANNING; `cmd_vel` zero in between |
| I2.5 | While SCANNING with live pose, do not publish a ball; rotate through `scan_rotation_rad` | SCANNING → GEOFENCE_SEARCH once swept yaw ≥ `scan_rotation_rad` (≈ 22 s at 0.30 rad/s), not at a fixed time |
| I2.6 | Change `state.mode` to HOLD at any active state | Any → IDLE; stop command sent |
| I2.7 | Change `state.armed` to False at any active state | Any → IDLE; stop command sent |
| I2.8 | While GEOFENCE_SEARCH, publish `ball_detected=True` | GEOFENCE_SEARCH → APPROACHING |
| I2.9 | While GEOFENCE_SEARCH, advance through all waypoints | GEOFENCE_SEARCH → NOT_FOUND |
| I2.10 | Set `/mavros/state.connected=False` while activated | Any → ERROR; `cmd_vel` zero; stays ERROR until deactivated |
| I2.11 | Stop publishing `/mavros/state` for > `mav_state_timeout_s` while activated | → ERROR |
| I2.12 | Stop publishing pose during GEOFENCE_SEARCH for > 3 s | → ERROR |
| I2.13 | Publish pose outside the FC circle radius during GEOFENCE_SEARCH | → ERROR |
| I2.14 | Stop the node (Ctrl-C) while moving | A zero-velocity setpoint is the last message on `cmd_vel` |

---

### 2.3 Geofence Retrieval — Async Param Fetch

Mock `/mavros/param/get_parameters` to return controlled responses.

| ID | Mock response | Expected behaviour |
|---|---|---|
| I3.1 | `FENCE_ENABLE=1`, `FENCE_TYPE=2` (circle), `FENCE_RADIUS=15.0` | `_fence_bounds = {N:15, S:-15, E:15, W:-15}`, `_fence_radius_m=15`; logged as FC fence; search waypoints all within 14 m (margin 1) |
| I3.2 | `FENCE_ENABLE=0` | Falls back to `params.yaml` values; logs "FENCE_ENABLE=0" |
| I3.3 | `FENCE_ENABLE=1`, `FENCE_TYPE=4` (polygon only, bit 1 not set) | Falls back to `params.yaml`; logs "no circle" |
| I3.4 | Service unavailable (timeout) | Falls back immediately; `_fence_initialized=True` within 5 s |
| I3.5 | `FENCE_RADIUS` call fails after `FENCE_TYPE` succeeds | Falls back; no crash |
| I3.6 | Re-activation after deactivation | Fence fetch only called once; `_fence_initialized` stays `True` |
| I3.7 | Config-file fallback after a circle was previously set | `_fence_radius_m` reset to `None` (rectangle used as-is) |

---

### 2.4 Velocity Commands — Output Verification

| ID | State | Expected `/mavros/setpoint_velocity/cmd_vel` |
|---|---|---|
| I4.1 | IDLE | `linear.x=0, angular.z=0` at 10 Hz |
| I4.2 | SCANNING | `linear.x=0, angular.z=0.30` at 10 Hz |
| I4.3 | APPROACHING, ball centred (bx≈0) | `linear.x=0.40, angular.z≈0` |
| I4.4 | APPROACHING, ball 0.3 rad right (bx>0), zero camera mount | `angular.z ≈ -0.24` (= -0.8 × 0.3); FLU convention (+z = left) |
| I4.4b | Same, with `camera_mount_yaw_rad=0.3` (camera turned left) | `angular.z ≈ 0` (ball now dead ahead of the rover) |
| I4.5 | Any state, speed would exceed cap | Clamped to `max_linear_speed=0.80` |
| I4.6 | Any state, yaw rate would exceed cap | Clamped to `max_angular_speed=0.80` |
| I4.7 | `frame_id` on all cmd_vel messages | Always `"base_link"` — informational only: MAVROS ignores it. Body-relative behaviour depends on `mav_frame: BODY_NED` (see H3.5) |
| I4.8 | `cmd_vel_topic` parameter changed | Setpoints published on the new topic |

---

## 3. Hardware-in-the-Loop (HIL) Tests

Uses ArduRover SITL (Software In The Loop) in place of real hardware. Requires MAVROS connected to SITL.

```bash
# Start ArduRover SITL
sim_vehicle.py -v Rover --console --map

# Connect MAVROS to SITL (launch with namespace:=mavros)
ros2 launch mavros apm.launch namespace:=mavros fcu_url:=udp://:14550@localhost:14555
```

### 3.1 Activation Handshake

| ID | Procedure | Expected |
|---|---|---|
| H1.1 | Arm SITL rover; switch mode to GUIDED via MAVLink console | Controller logs "Activation ON"; state → SCANNING |
| H1.2 | Switch SITL mode to HOLD | Controller logs "Activation OFF"; state → IDLE; cmd_vel = 0 |
| H1.3 | Disarm SITL rover while in GUIDED | Controller → IDLE; cmd_vel = 0 |
| H1.4 | Arm + GUIDED before node starts; start node | Node activates immediately on first `/mavros/state` message |

---

### 3.2 Geofence Fetch from SITL

| ID | Procedure | Expected |
|---|---|---|
| H2.1 | Set `FENCE_ENABLE=1, FENCE_TYPE=2, FENCE_RADIUS=20` in SITL params | Node reads and logs `radius=20.0 m` |
| H2.2 | Set `FENCE_ENABLE=0` in SITL | Node falls back to params.yaml; logs correct message |
| H2.3 | Do not configure fence; leave defaults | Node falls back gracefully |

---

### 3.3 Velocity Setpoint Acceptance

| ID | Procedure | Expected |
|---|---|---|
| H3.1 | Activate; verify SITL rover begins rotating | SITL position/heading changes; angular.z setpoints accepted |
| H3.2 | Inject mock ball position at bearing 0.5 rad right | SITL steers right; linear.x > 0 |
| H3.3 | Deactivate mid-motion (mode → HOLD) | SITL stops; cmd_vel zeros sent |
| H3.4 | Check setpoint rate under load | `/mavros/setpoint_velocity/cmd_vel` publishes at ≥ 2 Hz (MAVROS timeout threshold) |
| H3.5 | **Frame/sign check.** With MAVROS `setpoint_velocity.mav_frame: BODY_NED`, rover facing a non-cardinal heading, command `linear.x=0.4` | SITL moves along its own heading (not north/east). Repeat with default `LOCAL_NED` to confirm the difference |
| H3.6 | **Yaw sign check.** Command `angular.z=+0.3`, then inject a ball on the right and left | `+z` turns the rover left (CCW seen from above); ball on the right → rover turns right. Fix `cmd_vel` handling if reversed |

---

### 3.4 Lawnmower Search in SITL

| ID | Procedure | Expected |
|---|---|---|
| H4.1 | Activate; let scan timeout expire; observe SITL position | Rover traces lawnmower pattern; position stays within fence bounds |
| H4.2 | Inject ball detection mid-search | Rover breaks from search path; transitions to APPROACHING |
| H4.3 | Let search exhaust all waypoints | Controller transitions to NOT_FOUND; rover stays stopped until HOLD |
| H4.4 | Circle fence (`FENCE_RADIUS=20`): trace the full search | Rover stays within `radius − geofence_margin_m` of home; SITL fence never breached |
| H4.5 | Scan with SITL heading telemetry | Scan ends after ≈ 2π rad actually swept (check logged "°  swept"), not after a fixed time |
| H4.6 | Kill MAVROS (or SITL) mid-search | Controller → ERROR; `cmd_vel` zero |

---

## 4. Field Tests

Performed on the physical rover in a clear, safe outdoor area. Two operators required: one at the RC transmitter, one monitoring the companion computer.

### Pre-flight checklist

- [ ] Companion computer running; all three terminals ready (MAVROS, RealSense, ball tracker)
- [ ] `/ball_tracker/debug_image` visible on ground station monitor
- [ ] MAVROS connected; `/mavros/state` shows correct mode and arm status
- [ ] Geofence configured in Mission Planner; verify fetch logged by controller node
- [ ] Soccer ball placed 3 m in front of rover; confirm detection in debug image
- [ ] Kill switch (RC switch LOW = HOLD) tested before any autonomous movement
- [ ] Area clear of personnel within geofence boundary

---

### 4.1 Ball Detection — Static

| ID | Procedure | Pass criteria |
|---|---|---|
| F1.1 | Place white ball at 1 m, 3 m, 6 m | Detected at all distances; depth reading within ±0.1 m |
| F1.2 | Place ball at 30°, 60°, 90° left/right of camera centre | Detected; bearing error < 5° |
| F1.3 | Ball partially occluded (50%) | Detected or gracefully not detected; no false positive |
| F1.4 | Strong sunlight directly on ball | Adjust HSV if needed; document final working ranges |
| F1.5 | Ball absent from scene | No detection; rover remains stationary |
| F1.6 | `detector:=model`: repeat F1.1–F1.5 with the real model (incl. sunlight, white walls/sky, glare) | Detection at least as reliable as HSV; no false positives on walls/sky; record frame rate and latency |
| F1.7 | `detector:=tf`: repeat F1.6 | Same criteria; record frame rate. Latency must stay well below `ball_lost_timeout_s` (2 s) |
| F1.8 | Measure the camera mount (offset, yaw, pitch) and set `camera_mount_*`; place ball at a known 3 m ahead of the rover | Controller's computed distance/bearing within 0.1 m / 3° of truth |

---

### 4.2 Activation / Deactivation

| ID | Procedure | Pass criteria |
|---|---|---|
| F2.1 | Arm rover; flip RC switch to GUIDED | Controller activates within 1 s; scanning begins |
| F2.2 | Flip RC switch to HOLD while scanning | Rover stops within 0.5 s; state → IDLE |
| F2.3 | Disarm via RC while in GUIDED | Rover stops immediately |
| F2.4 | Flip switch to GUIDED without arming | Controller stays in IDLE; no movement |

---

### 4.3 Scan and Approach

| ID | Procedure | Pass criteria |
|---|---|---|
| F3.1 | Ball at 4 m, 45° left of rover heading | Rover rotates until ball detected; then approaches; stops within `arrived_distance_m` |
| F3.2 | Ball at 6 m, directly ahead | Rover approaches without rotation; stops at correct distance |
| F3.3 | Approach with ball offset — verify steering | Rover continuously corrects heading; arrives within 0.3 m of ball |
| F3.4 | Ball moves during approach | Rover tracks new position; still reaches ball |
| F3.5 | Ball removed during approach | Rover stops, then after `ball_lost_timeout_s` re-enters SCANNING |
| F3.6 | Ball behind rover; observe a full scan | Scan covers a complete 360° (measured rotation, ~22 s) before the geofence search begins |

---

### 4.4 Geofence Search

| ID | Procedure | Pass criteria |
|---|---|---|
| F4.1 | Hide ball outside scan cone; let scan timeout | Rover enters GEOFENCE_SEARCH; begins lawnmower pattern |
| F4.2 | Place ball inside geofence, hidden during scan | Rover finds ball during search; approaches and arrives |
| F4.3 | Ball absent from geofence | Rover completes full lawnmower; returns to IDLE |
| F4.4 | Verify rover stays within geofence during search | No waypoint outside configured bounds; for a circle fence, nothing beyond `radius − margin` |
| F4.5 | Arm at a spot clearly offset from home | If the rover leaves the fence radius the controller goes to ERROR and stops (confirms local-origin ≈ home assumption) |

---

### 4.5 Safety and Edge Cases

| ID | Procedure | Pass criteria |
|---|---|---|
| F5.1 | RC kill switch at full speed during approach | Rover stops within one control cycle (≤ 100 ms) |
| F5.2 | MAVROS connection lost (disconnect USB/telemetry) | Controller → ERROR within `mav_state_timeout_s`; cmd_vel zeros; rover stops via FC failsafe |
| F5.3 | RealSense disconnected mid-run | Detector stops publishing; position goes stale; rover stops, `ball_lost_timeout` fires; re-scanning begins (no driving on a stale position) |
| F5.6 | Stop the controller node (Ctrl-C) mid-approach | Rover stops (final zero setpoint) |
| F5.4 | Companion computer CPU spike | Verify cmd_vel rate stays ≥ 2 Hz under load (use `ros2 topic hz`) |
| F5.5 | Ball behind rover at start of scan | Full 360° rotation detects it; approaches correctly |

---

## 5. Regression Checks

Run after any code change before merging.

| ID | Check | Command |
|---|---|---|
| R1 | All Python files parse without errors | `python3 -m compileall -q rover_ball_tracker tests launch` |
| R2 | Unit test suite passes | `python3 -m pytest tests/ -v` |
| R3 | Package builds cleanly | `colcon build --packages-select rover_ball_tracker` |
| R4 | No import errors on node launch | `ros2 run rover_ball_tracker ball_detector` (and `ball_detector_model`, `ball_detector_tf` with a model configured; check startup logs) |
| R5 | State machine returns to IDLE on deactivation | Integration test I2.6 |

---

## 6. Known Limitations and Out of Scope

| Item | Notes |
|---|---|
| Polygon geofence | Only circle fences are fetched from the FC; polygon fence support requires MAVLink fence mission protocol |
| Obstacle avoidance | Depth data is used for ball localisation only; no obstacle map is maintained |
| Multi-ball scenes | Largest matching contour is used; no disambiguation between multiple balls |
| Night / low-light | HSV thresholds are tuned for daylight; IR or thermal not supported |
| Camera calibration drift | Intrinsics are read once from `/camera/color/camera_info` at startup |
| Camera mount | Mount pose is configured by parameters, not read from `tf2`; must be re-measured if the camera moves |
| Local-origin assumption | Search waypoints and the circle-fence guard assume the local-position origin is near home (where the FC fence is centred) |
| Model detectors unvalidated | The ONNX (`cv2.dnn`) and TensorFlow inference paths have only been unit-tested with synthetic tensors; run I1.7–I1.8 and F1.6–F1.7 with a real model before relying on them |
| Model class IDs | YOLO default `ball_class_id=32` (0-indexed COCO) vs TF `tf_class_id=37` (1-indexed); a fine-tuned model needs its own ID |
| Detector latency | Detectors run synchronously on the latest frame; slow CPU inference lowers the detection rate |
