# Test Plan — Rover Ball Tracker

## Scope

This plan covers verification of the `rover_ball_tracker` ROS2 package across four levels: unit, integration, hardware-in-the-loop (HIL), and field. Tests are ordered from least to most infrastructure required. All tests must pass before field deployment.

---

## Test Environment

| Level | Infrastructure needed |
|---|---|
| Unit | Python 3, pytest, OpenCV, numpy — no ROS2 required |
| Integration | ROS2 + MAVROS running, camera optional (bag files accepted) |
| HIL | Full stack: ROS2, MAVROS, SITL (ArduRover), RealSense or bag |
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
| U2.4 | Fence bounds from FC circle | `_fence_bounds = {'north':15,'south':-15,'east':15,'west':-15}` | Waypoints use FC-derived bounds, not params | `_fence_bounds` takes priority |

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

---

### 2.2 Rover Controller — State Transitions

Use mock publishers for `/mavros/state`, `/ball_tracker/ball_detected`, `/ball_tracker/ball_position`, and `/mavros/local_position/pose`. Mock the `/mavros/param/get` service.

| ID | Procedure | Expected state sequence |
|---|---|---|
| I2.1 | Publish `state.mode=GUIDED, armed=True`; mock param service returns `FENCE_ENABLE=0` | IDLE → (fence fallback) → SCANNING |
| I2.2 | While SCANNING, publish `ball_detected=True` + valid position | SCANNING → APPROACHING |
| I2.3 | While APPROACHING, publish position at `z=0.5 m` (< `arrived_distance_m=0.6`) | APPROACHING → ARRIVED |
| I2.4 | While APPROACHING, stop publishing `ball_detected=True` for > 2 s | APPROACHING → SCANNING |
| I2.5 | While SCANNING, do not publish ball for > `scan_timeout_s` | SCANNING → GEOFENCE_SEARCH |
| I2.6 | Change `state.mode` to HOLD at any active state | Any → IDLE; stop command sent |
| I2.7 | Change `state.armed` to False at any active state | Any → IDLE; stop command sent |
| I2.8 | While GEOFENCE_SEARCH, publish `ball_detected=True` | GEOFENCE_SEARCH → APPROACHING |
| I2.9 | While GEOFENCE_SEARCH, advance through all waypoints | GEOFENCE_SEARCH → IDLE |

---

### 2.3 Geofence Retrieval — Async Param Fetch

Mock `/mavros/param/get` to return controlled responses.

| ID | Mock response | Expected behaviour |
|---|---|---|
| I3.1 | `FENCE_ENABLE=1`, `FENCE_TYPE=2` (circle), `FENCE_RADIUS=15.0` | `_fence_bounds = {N:15, S:-15, E:15, W:-15}`; logged as FC fence |
| I3.2 | `FENCE_ENABLE=0` | Falls back to `params.yaml` values; logs "FENCE_ENABLE=0" |
| I3.3 | `FENCE_ENABLE=1`, `FENCE_TYPE=4` (polygon only, bit 1 not set) | Falls back to `params.yaml`; logs "no circle" |
| I3.4 | Service unavailable (timeout) | Falls back immediately; `_fence_initialized=True` within 5 s |
| I3.5 | `FENCE_RADIUS` call fails after `FENCE_TYPE` succeeds | Falls back; no crash |
| I3.6 | Re-activation after deactivation | Fence fetch only called once; `_fence_initialized` stays `True` |

---

### 2.4 Velocity Commands — Output Verification

| ID | State | Expected `/mavros/setpoint_velocity/cmd_vel` |
|---|---|---|
| I4.1 | IDLE | `linear.x=0, angular.z=0` at 10 Hz |
| I4.2 | SCANNING | `linear.x=0, angular.z=0.30` at 10 Hz |
| I4.3 | APPROACHING, ball centred (bx≈0) | `linear.x=0.40, angular.z≈0` |
| I4.4 | APPROACHING, ball 0.3 rad right (bx>0) | `angular.z ≈ -0.24` (= -0.8 × 0.3) |
| I4.5 | Any state, speed would exceed cap | Clamped to `max_linear_speed=0.80` |
| I4.6 | Any state, yaw rate would exceed cap | Clamped to `max_angular_speed=0.80` |
| I4.7 | `frame_id` on all cmd_vel messages | Always `"base_link"` |

---

## 3. Hardware-in-the-Loop (HIL) Tests

Uses ArduRover SITL (Software In The Loop) in place of real hardware. Requires MAVROS connected to SITL.

```bash
# Start ArduRover SITL
sim_vehicle.py -v Rover --console --map

# Connect MAVROS to SITL
ros2 launch mavros apm.launch fcu_url:=udp://:14550@localhost:14555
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

---

### 3.4 Lawnmower Search in SITL

| ID | Procedure | Expected |
|---|---|---|
| H4.1 | Activate; let scan timeout expire; observe SITL position | Rover traces lawnmower pattern; position stays within fence bounds |
| H4.2 | Inject ball detection mid-search | Rover breaks from search path; transitions to APPROACHING |
| H4.3 | Let search exhaust all waypoints | Controller transitions to IDLE; rover stops |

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
| F3.5 | Ball removed during approach | After `ball_lost_timeout_s`, rover re-enters SCANNING |

---

### 4.4 Geofence Search

| ID | Procedure | Pass criteria |
|---|---|---|
| F4.1 | Hide ball outside scan cone; let scan timeout | Rover enters GEOFENCE_SEARCH; begins lawnmower pattern |
| F4.2 | Place ball inside geofence, hidden during scan | Rover finds ball during search; approaches and arrives |
| F4.3 | Ball absent from geofence | Rover completes full lawnmower; returns to IDLE |
| F4.4 | Verify rover stays within geofence during search | No waypoint outside configured bounds |

---

### 4.5 Safety and Edge Cases

| ID | Procedure | Pass criteria |
|---|---|---|
| F5.1 | RC kill switch at full speed during approach | Rover stops within one control cycle (≤ 100 ms) |
| F5.2 | MAVROS connection lost (disconnect USB/telemetry) | MAVROS stops publishing; cmd_vel zeros; rover coasts to stop via FC failsafe |
| F5.3 | RealSense disconnected mid-run | `ball_detected` drops to False; `ball_lost_timeout` fires; re-scanning begins |
| F5.4 | Companion computer CPU spike | Verify cmd_vel rate stays ≥ 2 Hz under load (use `ros2 topic hz`) |
| F5.5 | Ball behind rover at start of scan | Full 360° rotation detects it; approaches correctly |

---

## 5. Regression Checks

Run after any code change before merging.

| ID | Check | Command |
|---|---|---|
| R1 | All Python files parse without errors | `python3 -m py_compile rover_ball_tracker/*.py` |
| R2 | Unit test suite passes | `python3 -m pytest tests/ -v` |
| R3 | Package builds cleanly | `colcon build --packages-select rover_ball_tracker` |
| R4 | No import errors on node launch | `ros2 run rover_ball_tracker ball_detector` (check startup logs) |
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
