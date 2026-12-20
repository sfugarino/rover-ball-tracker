"""
Rover controller node — main state machine.

States
------
IDLE            Waiting for activation via MAVLink mode message.
SCANNING        Rotating slowly to sweep for the ball.
APPROACHING     Ball visible; driving toward it.
GEOFENCE_SEARCH Ball not found after full rotation; lawnmower search.
ARRIVED         Within stop distance of ball.
ERROR           Unrecoverable fault; stopped.

Activation via MAVLink
----------------------
The RC switch sends a signal to the ArduRover autopilot which responds by
changing the vehicle flight mode.  MAVROS receives the resulting MAVLink
HEARTBEAT (containing the new mode) and republishes it on /mavros/state.
This node activates when it sees the configured mode (default: GUIDED) and
the rover is armed; it deactivates immediately when either condition drops.

The operator is responsible for arming and mode selection via the RC
transmitter.  This node never arms the rover or sets modes autonomously.

Geofence retrieval
------------------
On first MAVROS connection the node fetches ArduRover fence parameters:
  FENCE_ENABLE → FENCE_TYPE → FENCE_RADIUS  (circle fence, the common case)
The retrieved radius is used as the ±N/S/E/W bounds for the lawnmower search.
If the fetch fails (service unavailable, fence disabled, non-circle type) the
node falls back silently to the values in params.yaml.

MAVROS interaction
------------------
Velocity setpoints are published to /mavros/setpoint_velocity/cmd_vel at a
fixed rate (default 10 Hz).
"""

import math
from enum import Enum, auto
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseStamped, PointStamped, TwistStamped
from mavros_msgs.msg import State as MavState
from mavros_msgs.srv import ParamGet
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String


class State(Enum):
    IDLE = auto()
    SCANNING = auto()
    APPROACHING = auto()
    GEOFENCE_SEARCH = auto()
    ARRIVED = auto()
    ERROR = auto()


_SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


class RoverControllerNode(Node):

    def __init__(self):
        super().__init__('rover_controller')

        # --- Parameters ---
        # ArduRover mode that activates the ball-tracking routine.
        # Configure the RC switch in Mission Planner to change the vehicle
        # mode to this value; MAVROS relays the resulting MAVLink HEARTBEAT
        # to /mavros/state and this node activates in response.
        self.declare_parameter('activation_mode', 'GUIDED')

        self.declare_parameter('scan_angular_speed', 0.30)     # rad/s
        # Scan ends when the rover has actually rotated this far (measured from
        # the pose yaw) -- 2*pi plus ~5% margin.  scan_timeout_s is only a
        # backstop (e.g. rover stuck / pose unavailable): it must exceed
        # scan_rotation_rad / scan_angular_speed (~22 s at 0.30 rad/s).
        self.declare_parameter('scan_rotation_rad', 2.0 * math.pi * 1.05)
        self.declare_parameter('scan_timeout_s', 30.0)

        self.declare_parameter('approach_speed', 0.40)         # m/s forward
        self.declare_parameter('approach_kp_yaw', 0.80)        # bearing → yaw-rate gain
        self.declare_parameter('arrived_distance_m', 0.60)     # stop threshold
        self.declare_parameter('ball_lost_timeout_s', 2.0)     # re-scan after N s no detection

        # Fallback geofence — used when the FC has no fence configured or fetch fails.
        # Primary values come from the ArduRover FENCE_RADIUS parameter at runtime.
        self.declare_parameter('geofence_north_m', 10.0)
        self.declare_parameter('geofence_east_m', 10.0)
        self.declare_parameter('geofence_south_m', -10.0)
        self.declare_parameter('geofence_west_m', -10.0)
        self.declare_parameter('geofence_lane_spacing_m', 2.0)
        self.declare_parameter('geofence_waypoint_speed', 0.50)    # m/s
        self.declare_parameter('geofence_wp_accept_radius_m', 1.0)
        # Inset applied to circle fences from the FC so the lawnmower path
        # (and tracking error) stays inside the real fence.
        self.declare_parameter('geofence_margin_m', 1.0)

        # Camera mounting relative to base_link (FLU: x forward, y left).
        # pitch > 0 = camera tilted down, yaw > 0 = camera turned left (CCW).
        self.declare_parameter('camera_mount_x_m', 0.0)
        self.declare_parameter('camera_mount_y_m', 0.0)
        self.declare_parameter('camera_mount_yaw_rad', 0.0)
        self.declare_parameter('camera_mount_pitch_rad', 0.0)

        # Output.  NOTE: MAVROS ignores the header frame_id; the frame the twist
        # is interpreted in is the setpoint_velocity plugin's `mav_frame`
        # parameter.  For body-relative commands set mav_frame: BODY_NED.
        self.declare_parameter('cmd_vel_topic', '/mavros/setpoint_velocity/cmd_vel')

        # Fault detection (-> ERROR state while activated)
        self.declare_parameter('pose_timeout_s', 1.0)
        self.declare_parameter('mav_state_timeout_s', 5.0)

        self.declare_parameter('max_linear_speed', 0.80)   # m/s hard cap
        self.declare_parameter('max_angular_speed', 0.80)  # rad/s hard cap
        self.declare_parameter('cmd_vel_rate_hz', 10.0)

        # --- Runtime state ---
        self._state = State.IDLE
        self._ball_detected = False
        self._ball_position: Optional[PointStamped] = None
        self._ball_position_time_s: Optional[float] = None
        self._ball_last_valid_s: Optional[float] = None

        self._mav_state: Optional[MavState] = None
        self._current_pose: Optional[PoseStamped] = None
        self._current_yaw_rad: float = 0.0
        self._mav_state_time_s: Optional[float] = None
        self._pose_time_s: Optional[float] = None

        self._scan_start_time_s: Optional[float] = None
        self._scan_angle_rad: float = 0.0
        self._scan_last_t_s: Optional[float] = None
        self._scan_last_yaw: Optional[float] = None

        self._geofence_waypoints: list[tuple[float, float]] = []
        self._geofence_wp_index: int = 0

        # Active geofence bounds (ENU metres from home).  Populated by
        # _start_fence_fetch(); overridden from params if FC fetch fails.
        self._fence_bounds: dict[str, float] = {}
        # Circle-fence radius from the FC (None for rectangle/config fence).
        self._fence_radius_m: Optional[float] = None
        self._fence_initialized: bool = False
        self._fence_fetching: bool = False

        # --- Subscriptions ---
        self.create_subscription(Bool, '/ball_tracker/ball_detected',
                                 self._ball_detected_cb, 10)
        self.create_subscription(PointStamped, '/ball_tracker/ball_position',
                                 self._ball_position_cb, 10)
        self.create_subscription(MavState, '/mavros/state',
                                 self._mav_state_cb, qos_profile=_SENSOR_QOS)
        self.create_subscription(PoseStamped, '/mavros/local_position/pose',
                                 self._pose_cb, qos_profile=_SENSOR_QOS)

        # --- Publishers ---
        self._cmd_vel_pub = self.create_publisher(
            TwistStamped, self.get_parameter('cmd_vel_topic').value, 10)
        self._state_pub = self.create_publisher(
            String, '/ball_tracker/controller_state', 10)

        # --- MAVROS service clients ---
        self._param_get_cli = self.create_client(ParamGet, '/mavros/param/get')

        # --- Control timer ---
        rate = self.get_parameter('cmd_vel_rate_hz').value
        self.create_timer(1.0 / rate, self._control_loop)

        self.get_logger().info('Rover controller started — waiting for RC switch.')

    # ------------------------------------------------------------------ #
    #  Subscribers                                                         #
    # ------------------------------------------------------------------ #

    def _ball_detected_cb(self, msg: Bool):
        self._ball_detected = msg.data

    def _ball_position_cb(self, msg: PointStamped):
        self._ball_position = msg
        self._ball_position_time_s = self._now()

    def _mav_state_cb(self, msg: MavState):
        prev = self._mav_state
        self._mav_state = msg
        self._mav_state_time_s = self._now()
        if prev is not None:
            was = self._is_activated(prev)
            now = self._is_activated(msg)
            if was != now:
                self.get_logger().info(
                    f'Activation {"ON" if now else "OFF"} '
                    f'(mode={msg.mode}, armed={msg.armed})')

    def _pose_cb(self, msg: PoseStamped):
        self._current_pose = msg
        self._pose_time_s = self._now()
        q = msg.pose.orientation
        # Convert quaternion to ENU yaw (rad): east=0, north=π/2
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self._current_yaw_rad = math.atan2(siny, cosy)

    # ------------------------------------------------------------------ #
    #  Main control loop                                                   #
    # ------------------------------------------------------------------ #

    def _control_loop(self):
        self._pub_state()

        if not self._is_activated():
            if self._state is not State.IDLE:
                self.get_logger().info('Deactivated — IDLE')
                self._set_state(State.IDLE)
            self._stop()
            return

        fault = self._check_faults()
        if fault is not None and self._state is not State.ERROR:
            self.get_logger().error(f'Fault: {fault} — ERROR, stopping.')
            self._set_state(State.ERROR)

        dispatch = {
            State.IDLE:            self._handle_idle,
            State.SCANNING:        self._handle_scanning,
            State.APPROACHING:     self._handle_approaching,
            State.GEOFENCE_SEARCH: self._handle_geofence_search,
            State.ARRIVED:         self._handle_arrived,
            State.ERROR:           self._stop,
        }
        dispatch[self._state]()

    # ------------------------------------------------------------------ #
    #  State handlers                                                      #
    # ------------------------------------------------------------------ #

    def _handle_idle(self):
        # _control_loop only reaches here when _is_activated() is True, meaning
        # the autopilot is armed and in the activation mode (GUIDED by default).
        # Kick off a one-time geofence fetch from the FC as soon as we have comms.
        if not self._fence_initialized and not self._fence_fetching:
            self._start_fence_fetch()
            return  # Wait for async fetch to complete

        if not self._fence_initialized:
            return

        self.get_logger().info('Activated + fence ready — starting rotation scan.')
        self._set_state(State.SCANNING)

    def _handle_scanning(self):
        now = self._now()

        if self._scan_start_time_s is None:
            self._scan_start_time_s = now

        if self._ball_valid():
            self.get_logger().info('Ball detected during scan — approaching.')
            self._set_state(State.APPROACHING)
            return

        ang = self.get_parameter('scan_angular_speed').value
        self._update_scan_angle(now, ang)

        done_angle = self._scan_angle_rad >= self.get_parameter('scan_rotation_rad').value
        timed_out = now - self._scan_start_time_s >= self.get_parameter('scan_timeout_s').value
        if done_angle or timed_out:
            self.get_logger().info(
                f'Scan finished ({"full rotation" if done_angle else "timeout"}, '
                f'{math.degrees(self._scan_angle_rad):.0f}° swept) — '
                'starting geofence search.')
            self._init_geofence_waypoints()
            self._set_state(State.GEOFENCE_SEARCH)
            return

        self._send_vel(0.0, ang)

    def _update_scan_angle(self, now: float, commanded_ang: float):
        """Accumulate rotation swept during the scan (pose yaw, else open-loop)."""
        dt = 0.0 if self._scan_last_t_s is None else now - self._scan_last_t_s
        self._scan_last_t_s = now
        if self._pose_fresh():
            if self._scan_last_yaw is not None:
                delta = self._wrap_angle(self._current_yaw_rad - self._scan_last_yaw)
                self._scan_angle_rad += abs(delta)
            self._scan_last_yaw = self._current_yaw_rad
        else:
            self._scan_last_yaw = None
            self._scan_angle_rad += abs(commanded_ang) * dt

    def _handle_approaching(self):
        now = self._now()
        lost_timeout = self.get_parameter('ball_lost_timeout_s').value

        if not self._ball_valid():
            # No fresh detection+position: hold still, and re-scan once the
            # ball has been missing for ball_lost_timeout_s.
            self._stop()
            if (self._ball_last_valid_s is None
                    or now - self._ball_last_valid_s > lost_timeout):
                self.get_logger().info('Ball lost — re-scanning.')
                self._set_state(State.SCANNING)
            return
        self._ball_last_valid_s = now

        forward, left = self._ball_in_body(self._ball_position)
        horiz_dist = math.hypot(forward, left)
        bearing_rad = math.atan2(left, forward)   # positive → ball to the left

        if horiz_dist < self.get_parameter('arrived_distance_m').value:
            self.get_logger().info(f'Arrived! Distance to ball: {horiz_dist:.2f} m')
            self._set_state(State.ARRIVED)
            return

        # ROS body frame is FLU: +angular.z turns left, so ball left → +yaw rate.
        kp = self.get_parameter('approach_kp_yaw').value
        fwd = min(self.get_parameter('approach_speed').value,
                  self.get_parameter('max_linear_speed').value)
        ang = kp * bearing_rad
        self._send_vel(fwd, ang)

    def _handle_geofence_search(self):
        if not self._geofence_waypoints:
            self.get_logger().warn('No waypoints in geofence — returning to IDLE.')
            self._set_state(State.IDLE)
            return

        if self._ball_valid():
            self.get_logger().info('Ball found during geofence search — approaching.')
            self._set_state(State.APPROACHING)
            return

        if self._geofence_wp_index >= len(self._geofence_waypoints):
            self.get_logger().info('Geofence exhausted without finding ball — IDLE.')
            self._set_state(State.IDLE)
            return

        if not self._pose_fresh():
            self._stop()
            return

        wp_x, wp_y = self._geofence_waypoints[self._geofence_wp_index]
        px = self._current_pose.pose.position.x
        py = self._current_pose.pose.position.y
        dx, dy = wp_x - px, wp_y - py
        dist = math.hypot(dx, dy)

        # Hard guard: never keep driving outside a circle fence.  (Assumes the
        # local-position origin is at/near home, where the FC fence is centred.)
        if (self._fence_radius_m is not None
                and math.hypot(px, py) > self._fence_radius_m):
            self.get_logger().error('Rover outside geofence radius — ERROR.')
            self._set_state(State.ERROR)
            self._stop()
            return

        if dist < self.get_parameter('geofence_wp_accept_radius_m').value:
            self.get_logger().info(
                f'Waypoint {self._geofence_wp_index + 1}/'
                f'{len(self._geofence_waypoints)} reached.')
            self._geofence_wp_index += 1
            return

        target_yaw = math.atan2(dy, dx)    # ENU: x=east, y=north
        heading_err = self._wrap_angle(target_yaw - self._current_yaw_rad)

        speed = self.get_parameter('geofence_waypoint_speed').value
        fwd = speed * max(0.0, math.cos(heading_err))  # slow on tight turns
        ang = 1.2 * heading_err
        self._send_vel(fwd, ang)

    def _handle_arrived(self):
        self._stop()
        # Remain in ARRIVED until RC is toggled off

    # ------------------------------------------------------------------ #
    #  Geofence: fetch from flight controller                              #
    # ------------------------------------------------------------------ #

    def _start_fence_fetch(self):
        """
        Begin an async chain to read ArduRover fence params via MAVROS.

        Chain: FENCE_ENABLE → FENCE_TYPE → FENCE_RADIUS
        Falls back to config values at any failure point.
        Done-callbacks run in the executor thread — no locking needed.
        """
        if not self._param_get_cli.service_is_ready():
            self.get_logger().warn(
                'MAVROS param service not ready — using config file geofence.')
            self._apply_config_geofence()
            return

        self._fence_fetching = True
        self.get_logger().info('Fetching geofence from ArduRover flight controller...')
        req = ParamGet.Request()
        req.param_id = 'FENCE_ENABLE'
        future = self._param_get_cli.call_async(req)
        future.add_done_callback(self._on_fence_enable)

    def _on_fence_enable(self, future):
        try:
            result = future.result()
            if not result.success or result.value.integer == 0:
                self.get_logger().info(
                    'FENCE_ENABLE=0 on FC — using config file geofence.')
                self._apply_config_geofence()
                return
        except Exception as exc:
            self.get_logger().warn(
                f'FENCE_ENABLE fetch error: {exc} — using config file geofence.')
            self._apply_config_geofence()
            return

        req = ParamGet.Request()
        req.param_id = 'FENCE_TYPE'
        future = self._param_get_cli.call_async(req)
        future.add_done_callback(self._on_fence_type)

    def _on_fence_type(self, future):
        """
        ArduRover FENCE_TYPE bitmask:
          bit 0 (1) = max altitude   bit 1 (2) = circle   bit 2 (4) = polygon
        We only handle circle fences here; polygon support requires the fence
        mission protocol (MAV_MISSION_TYPE_FENCE) which varies by MAVROS version.
        """
        try:
            result = future.result()
            fence_type = int(result.value.integer) if result.success else 0
        except Exception:
            fence_type = 0

        circle_enabled = bool(fence_type & 2)
        if not circle_enabled:
            self.get_logger().info(
                f'FC fence type={fence_type} (no circle) — using config file geofence.')
            self._apply_config_geofence()
            return

        req = ParamGet.Request()
        req.param_id = 'FENCE_RADIUS'
        future = self._param_get_cli.call_async(req)
        future.add_done_callback(self._on_fence_radius)

    def _on_fence_radius(self, future):
        try:
            result = future.result()
            if result.success and result.value.real > 0.0:
                r = float(result.value.real)
                self._fence_radius_m = r
                # Circle fence → symmetric bounding box in local ENU
                self._fence_bounds = {
                    'north':  r,
                    'south': -r,
                    'east':   r,
                    'west':  -r,
                }
                self.get_logger().info(
                    f'Geofence from FC: circle radius={r:.1f} m '
                    f'(±{r:.1f} m N/S/E/W from home)')
            else:
                self.get_logger().warn(
                    'FENCE_RADIUS fetch failed — using config file geofence.')
                self._apply_config_geofence()
        except Exception as exc:
            self.get_logger().warn(
                f'FENCE_RADIUS fetch error: {exc} — using config file geofence.')
            self._apply_config_geofence()
        finally:
            self._fence_fetching = False
            self._fence_initialized = True

    def _apply_config_geofence(self):
        """Load geofence bounds from params.yaml (fallback path)."""
        self._fence_radius_m = None
        self._fence_bounds = {
            'north': self.get_parameter('geofence_north_m').value,
            'south': self.get_parameter('geofence_south_m').value,
            'east':  self.get_parameter('geofence_east_m').value,
            'west':  self.get_parameter('geofence_west_m').value,
        }
        self._fence_fetching = False
        self._fence_initialized = True
        self.get_logger().info(
            'Geofence from config: '
            f"N={self._fence_bounds['north']:.1f} "
            f"S={self._fence_bounds['south']:.1f} "
            f"E={self._fence_bounds['east']:.1f} "
            f"W={self._fence_bounds['west']:.1f} m")

    # ------------------------------------------------------------------ #
    #  Geofence: lawnmower waypoint generation                            #
    # ------------------------------------------------------------------ #

    def _init_geofence_waypoints(self):
        """
        Generate a lawnmower (boustrophedon) path within the geofence rectangle.
        Uses bounds retrieved from the FC (or config fallback).
        Coordinates are local ENU offsets (m) from the arming/home position.
        """
        north   = self._fence_bounds.get('north', self.get_parameter('geofence_north_m').value)
        south   = self._fence_bounds.get('south', self.get_parameter('geofence_south_m').value)
        east    = self._fence_bounds.get('east',  self.get_parameter('geofence_east_m').value)
        west    = self._fence_bounds.get('west',  self.get_parameter('geofence_west_m').value)
        spacing = self.get_parameter('geofence_lane_spacing_m').value

        waypoints: list[tuple[float, float]] = []
        go_east = True

        # Circle fence: keep every lane inside (radius - margin).  Lane ends
        # lie on that circle and the circle is convex, so the straight links
        # between lanes stay inside too.
        circle_r: Optional[float] = None
        if self._fence_radius_m is not None:
            circle_r = self._fence_radius_m - self.get_parameter('geofence_margin_m').value
            if circle_r <= 0.0:
                self.get_logger().warn('Geofence margin >= radius — no search path.')
                self._geofence_waypoints = []
                self._geofence_wp_index = 0
                return

        northing = south if circle_r is None else max(south, -circle_r)
        while northing <= north + 1e-6:
            lo, hi = west, east
            if circle_r is not None:
                if abs(northing) > circle_r:
                    northing += spacing
                    continue
                half = math.sqrt(max(0.0, circle_r ** 2 - northing ** 2))
                lo, hi = max(west, -half), min(east, half)
            if go_east:
                waypoints.append((lo, northing))
                waypoints.append((hi, northing))
            else:
                waypoints.append((hi, northing))
                waypoints.append((lo, northing))
            northing += spacing
            go_east = not go_east

        self._geofence_waypoints = waypoints
        self._geofence_wp_index = 0
        self.get_logger().info(
            f'Geofence lawnmower: {len(waypoints)} waypoints over '
            f'{north - south:.0f}×{east - west:.0f} m area.')

    # ------------------------------------------------------------------ #
    #  Activation                                                          #
    # ------------------------------------------------------------------ #

    def _is_activated(self, state: Optional[MavState] = None) -> bool:
        """
        True when the autopilot has signalled activation via MAVLink.

        The RC switch → autopilot mode change → MAVROS /mavros/state → here.
        The rover must also be armed; an unarmed GUIDED mode is ignored.
        """
        s = state if state is not None else self._mav_state
        if s is None:
            return False
        activation_mode = self.get_parameter('activation_mode').value
        return s.armed and s.mode == activation_mode

    # ------------------------------------------------------------------ #
    #  Validity / fault checks                                             #
    # ------------------------------------------------------------------ #

    def _ball_valid(self) -> bool:
        """True when the detector reports a ball AND its position is fresh."""
        if not self._ball_detected or self._ball_position is None:
            return False
        if self._ball_position_time_s is None:
            return False
        age = self._now() - self._ball_position_time_s
        return age <= self.get_parameter('ball_lost_timeout_s').value

    def _pose_fresh(self) -> bool:
        if self._current_pose is None or self._pose_time_s is None:
            return False
        return self._now() - self._pose_time_s <= self.get_parameter('pose_timeout_s').value

    def _check_faults(self) -> Optional[str]:
        """Return a description of an active fault, or None."""
        s = self._mav_state
        if s is not None and not getattr(s, 'connected', True):
            return 'MAVROS lost connection to the flight controller'
        if (self._mav_state_time_s is not None
                and self._now() - self._mav_state_time_s
                > self.get_parameter('mav_state_timeout_s').value):
            return '/mavros/state is stale'
        if self._state is State.GEOFENCE_SEARCH:
            limit = 3.0 * self.get_parameter('pose_timeout_s').value
            if (self._pose_time_s is None
                    or self._now() - self._pose_time_s > limit):
                return 'local position is missing/stale during geofence search'
        return None

    def _ball_in_body(self, ball: PointStamped) -> tuple[float, float]:
        """
        Ball position in base_link (FLU) as (forward, left) metres, applying the
        camera mount pitch/yaw/offset.  Optical frame: x right, y down, z fwd.
        """
        # Optical → camera FLU
        cf, cl, cu = ball.point.z, -ball.point.x, -ball.point.y
        pitch = self.get_parameter('camera_mount_pitch_rad').value
        yaw = self.get_parameter('camera_mount_yaw_rad').value
        # Pitch down about the left axis (only forward/up mix; left unchanged)
        bf = cf * math.cos(pitch) + cu * math.sin(pitch)
        bl = cl
        # Yaw about up
        f = bf * math.cos(yaw) - bl * math.sin(yaw)
        l = bf * math.sin(yaw) + bl * math.cos(yaw)
        return (f + self.get_parameter('camera_mount_x_m').value,
                l + self.get_parameter('camera_mount_y_m').value)

    # ------------------------------------------------------------------ #
    #  MAVROS helpers                                                      #
    # ------------------------------------------------------------------ #

    def _send_vel(self, linear_x: float, angular_z: float):
        max_lin = self.get_parameter('max_linear_speed').value
        max_ang = self.get_parameter('max_angular_speed').value
        linear_x  = max(-max_lin, min(max_lin, linear_x))
        angular_z = max(-max_ang, min(max_ang, angular_z))

        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'   # body-relative velocity
        msg.twist.linear.x  = float(linear_x)
        msg.twist.angular.z = float(angular_z)
        self._cmd_vel_pub.publish(msg)

    def _stop(self):
        self._send_vel(0.0, 0.0)

    # ------------------------------------------------------------------ #
    #  Utilities                                                           #
    # ------------------------------------------------------------------ #

    def _set_state(self, new: State):
        old = self._state
        if new is State.SCANNING:
            self._scan_start_time_s = None
            self._scan_angle_rad = 0.0
            self._scan_last_t_s = None
            self._scan_last_yaw = None
        if new is State.APPROACHING:
            self._ball_last_valid_s = self._now()
        self._state = new
        self.get_logger().info(f'State: {old.name} → {new.name}')

    def _pub_state(self):
        self._state_pub.publish(String(data=self._state.name))

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def _wrap_angle(a: float) -> float:
        while a >  math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a


def main(args=None):
    rclpy.init(args=args)
    node = RoverControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Leave the autopilot with an explicit zero-velocity setpoint.
        try:
            node._stop()
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()
