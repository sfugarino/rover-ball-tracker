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
        self.declare_parameter('scan_timeout_s', 15.0)         # full-rotation budget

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

        self.declare_parameter('max_linear_speed', 0.80)   # m/s hard cap
        self.declare_parameter('max_angular_speed', 0.80)  # rad/s hard cap
        self.declare_parameter('cmd_vel_rate_hz', 10.0)

        # --- Runtime state ---
        self._state = State.IDLE
        self._ball_detected = False
        self._ball_position: Optional[PointStamped] = None
        self._ball_last_seen_s: Optional[float] = None

        self._mav_state: Optional[MavState] = None
        self._current_pose: Optional[PoseStamped] = None
        self._current_yaw_rad: float = 0.0

        self._scan_start_time_s: Optional[float] = None

        self._geofence_waypoints: list[tuple[float, float]] = []
        self._geofence_wp_index: int = 0

        # Active geofence bounds (ENU metres from home).  Populated by
        # _start_fence_fetch(); overridden from params if FC fetch fails.
        self._fence_bounds: dict[str, float] = {}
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
            TwistStamped, '/mavros/setpoint_velocity/cmd_vel', 10)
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
        if msg.data:
            self._ball_last_seen_s = self._now()

    def _ball_position_cb(self, msg: PointStamped):
        self._ball_position = msg

    def _mav_state_cb(self, msg: MavState):
        prev = self._mav_state
        self._mav_state = msg
        if prev is not None:
            was = self._is_activated(prev)
            now = self._is_activated(msg)
            if was != now:
                self.get_logger().info(
                    f'Activation {"ON" if now else "OFF"} '
                    f'(mode={msg.mode}, armed={msg.armed})')

    def _pose_cb(self, msg: PoseStamped):
        self._current_pose = msg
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

        if self._ball_detected and self._ball_position is not None:
            self.get_logger().info('Ball detected during scan — approaching.')
            self._set_state(State.APPROACHING)
            return

        if now - self._scan_start_time_s >= self.get_parameter('scan_timeout_s').value:
            self.get_logger().info('Scan timeout — starting geofence search.')
            self._init_geofence_waypoints()
            self._set_state(State.GEOFENCE_SEARCH)
            return

        ang = self.get_parameter('scan_angular_speed').value
        self._send_vel(0.0, ang)

    def _handle_approaching(self):
        now = self._now()
        lost_timeout = self.get_parameter('ball_lost_timeout_s').value

        if not self._ball_detected or self._ball_position is None:
            if (self._ball_last_seen_s is not None
                    and now - self._ball_last_seen_s > lost_timeout):
                self.get_logger().info('Ball lost — re-scanning.')
                self._set_state(State.SCANNING)
            return

        # Camera optical frame: x=right, y=down, z=forward
        bx = self._ball_position.point.x
        bz = self._ball_position.point.z
        horiz_dist = math.hypot(bx, bz)
        bearing_rad = math.atan2(bx, bz)   # positive → ball to the right

        if horiz_dist < self.get_parameter('arrived_distance_m').value:
            self.get_logger().info(f'Arrived! Distance to ball: {horiz_dist:.2f} m')
            self._set_state(State.ARRIVED)
            return

        # Proportional bearing correction: ball right → turn right (−angular.z in ROS)
        kp = self.get_parameter('approach_kp_yaw').value
        fwd = min(self.get_parameter('approach_speed').value,
                  self.get_parameter('max_linear_speed').value)
        ang = -kp * bearing_rad
        self._send_vel(fwd, ang)

    def _handle_geofence_search(self):
        if not self._geofence_waypoints:
            self.get_logger().warn('No waypoints in geofence — returning to IDLE.')
            self._set_state(State.IDLE)
            return

        if self._ball_detected and self._ball_position is not None:
            self.get_logger().info('Ball found during geofence search — approaching.')
            self._set_state(State.APPROACHING)
            return

        if self._geofence_wp_index >= len(self._geofence_waypoints):
            self.get_logger().info('Geofence exhausted without finding ball — IDLE.')
            self._set_state(State.IDLE)
            return

        if self._current_pose is None:
            return

        wp_x, wp_y = self._geofence_waypoints[self._geofence_wp_index]
        px = self._current_pose.pose.position.x
        py = self._current_pose.pose.position.y
        dx, dy = wp_x - px, wp_y - py
        dist = math.hypot(dx, dy)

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
        northing = south
        go_east = True

        while northing <= north + 1e-6:
            if go_east:
                waypoints.append((west, northing))
                waypoints.append((east, northing))
            else:
                waypoints.append((east, northing))
                waypoints.append((west, northing))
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
        node.destroy_node()
        rclpy.try_shutdown()
