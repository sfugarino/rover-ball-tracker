#!/usr/bin/env python3
"""Play fetch with the simulated rover.

The ball sits at a fixed spot in the yard and is "seen" only when it is in front
of the simulated camera.  After each catch it jumps somewhere new.  The game
switches the rover to HOLD and back to GUIDED between rounds; it never arms it.

To stop, press Ctrl+C here first, then switch to HOLD and disarm.

For the simulator only: it does nothing unless the flight controller is SITL.
Do not run it together with fake_ball.py or a real detector.

    /usr/bin/python3 sim/fetch_game.py
    ... --ros-args -p max_jump_m:=15.0     # hide the ball farther away
"""
import math
import random

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from mavros_msgs.msg import State as MavState
from mavros_msgs.srv import SetMode
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

_SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=1)

HALF_FOV_RAD = math.radians(35.0)   # roughly a RealSense colour camera
MIN_RANGE_M = 0.3
MAX_RANGE_M = 8.0                   # matches the detector's max_depth_m
MIN_JUMP_M = 3.0


def ball_in_body(rover_x, rover_y, yaw, ball_x, ball_y):
    """Ball as (forward, left) metres from the rover.  ENU, yaw 0 = east."""
    dx, dy = ball_x - rover_x, ball_y - rover_y
    return (dx * math.cos(yaw) + dy * math.sin(yaw),
            dy * math.cos(yaw) - dx * math.sin(yaw))


def visible(forward, left):
    distance = math.hypot(forward, left)
    return (MIN_RANGE_M <= distance <= MAX_RANGE_M
            and abs(math.atan2(left, forward)) <= HALF_FOV_RAD)


def new_spot(rover_x, rover_y, max_jump, field_radius, rng=random):
    """A spot MIN_JUMP_M..max_jump from the rover, within field_radius of home."""
    max_jump = max(max_jump, MIN_JUMP_M)
    for _ in range(100):
        bearing = rng.uniform(-math.pi, math.pi)
        distance = rng.uniform(MIN_JUMP_M, max_jump)
        x = rover_x + distance * math.cos(bearing)
        y = rover_y + distance * math.sin(bearing)
        if math.hypot(x, y) <= field_radius:
            return x, y
    return 0.0, 0.0     # the rover is far outside the field: bring it home


class FetchGame(Node):

    def __init__(self):
        super().__init__('fetch_game')
        self.declare_parameter('max_jump_m', 7.0)
        # Keep inside the search area: fence radius 22 m less its margin.
        self.declare_parameter('field_radius_m', 18.0)
        self.declare_parameter('celebrate_s', 3.0)

        self._pose = None
        self._mav = None
        self._state = None
        self._ball = None               # (east, north)
        self._is_sim = False
        self._param_future = None
        self._mode_future = None
        self._last_request_s = -10.0
        self._phase = 'PLAYING'         # PLAYING, CELEBRATE, RESET
        self._phase_since_s = 0.0
        self._round_since_s = None
        self._catches = 0
        self._moved = False             # ball already moved in this RESET

        self.create_subscription(PoseStamped, '/mavros/local_position/pose',
                                 self._pose_cb, _SENSOR_QOS)
        self.create_subscription(MavState, '/mavros/state', self._mav_cb, _SENSOR_QOS)
        self.create_subscription(String, '/ball_tracker/controller_state',
                                 self._state_cb, 10)
        self._detected = self.create_publisher(Bool, '/ball_tracker/ball_detected', 10)
        self._position = self.create_publisher(
            PointStamped, '/ball_tracker/ball_position', 10)
        self._param_cli = self.create_client(GetParameters,
                                             '/mavros/param/get_parameters')
        self._mode_cli = self.create_client(SetMode, '/mavros/set_mode')
        self.create_timer(0.1, self._tick)
        self.get_logger().info('Waiting for the simulator and MAVROS...')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _pose_cb(self, msg):
        self._pose = msg.pose

    def _mav_cb(self, msg):
        self._mav = msg

    def _yaw(self):
        q = self._pose.orientation
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _hide_ball(self):
        p = self._pose.position
        self._ball = new_spot(p.x, p.y, self.get_parameter('max_jump_m').value,
                              self.get_parameter('field_radius_m').value)
        away = math.hypot(self._ball[0] - p.x, self._ball[1] - p.y)
        self.get_logger().info(
            f'Ball at east {self._ball[0]:+.1f}, north {self._ball[1]:+.1f} m '
            f'({away:.1f} m from the rover).')

    def _state_cb(self, msg):
        previous, self._state = self._state, msg.data
        if msg.data == previous:
            return
        if msg.data == 'SCANNING' and self._round_since_s is None:
            self._round_since_s = self._now()
        elif msg.data == 'ARRIVED' and self._phase == 'PLAYING' and self._ball:
            self._catches += 1
            took = ('' if self._round_since_s is None
                    else f' in {self._now() - self._round_since_s:.0f} s')
            self.get_logger().info(f'*** CAUGHT IT{took}!  Score: {self._catches} ***')
            self._phase, self._phase_since_s = 'CELEBRATE', self._now()
        elif msg.data in ('NOT_FOUND', 'STALLED', 'ERROR'):
            self.get_logger().warn(
                f'Round over: {msg.data}.  Switch to HOLD, then GUIDED, to play on.')
        elif msg.data == 'IDLE' and previous in ('NOT_FOUND', 'STALLED', 'ERROR'):
            self._ball, self._round_since_s = None, None

    def _check_simulator(self):
        """Only SITL has SIM_ parameters; stay silent on anything else."""
        if self._param_future is not None and not self._param_future.done():
            return
        if self._now() - self._last_request_s < 2.0 or not self._param_cli.service_is_ready():
            return
        if self._param_future is not None:
            values = self._param_future.result().values
            if values and values[0].type != ParameterType.PARAMETER_NOT_SET:
                self._is_sim = True
                self.get_logger().info(
                    'Simulator found.  Arm and switch to GUIDED to play.')
                return
        self._last_request_s = self._now()
        self._param_future = self._param_cli.call_async(
            GetParameters.Request(names=['SIM_SPEEDUP']))

    def _set_mode(self, mode):
        """Ask for a mode, at most every 2 s."""
        if self._now() - self._last_request_s < 2.0 or not self._mode_cli.service_is_ready():
            return False
        self._last_request_s = self._now()
        self._mode_future = self._mode_cli.call_async(SetMode.Request(custom_mode=mode))
        return True

    def _next_round(self):
        """Between rounds: HOLD, move the ball, GUIDED."""
        if self._phase == 'CELEBRATE':
            if self._now() - self._phase_since_s < self.get_parameter('celebrate_s').value:
                return
            # Never override someone who stopped the rover in the meantime.
            if not (self._mav.armed and self._mav.mode == 'GUIDED'):
                self._stop_resetting()
            elif self._set_mode('HOLD'):
                self._phase, self._moved = 'RESET', False
        elif not self._mav.armed or self._mav.mode not in ('GUIDED', 'HOLD'):
            self._stop_resetting()
        elif self._state != 'IDLE':
            if self._mav.mode == 'GUIDED':
                self._set_mode('HOLD')      # the first request did not take
        else:
            if not self._moved:
                self._ball, self._round_since_s = None, None
                self._hide_ball()
                self._moved = True
            if self._mav.mode == 'HOLD':
                self._set_mode('GUIDED')

    def _stop_resetting(self):
        self.get_logger().info('Rover was stopped.  Switch to GUIDED and arm to play on.')
        self._phase = 'PLAYING'
        self._ball, self._round_since_s = None, None

    def _tick(self):
        if not self._is_sim:
            self._check_simulator()
            return
        if self._pose is None or self._mav is None:
            self._detected.publish(Bool(data=False))
            return
        if self._ball is None:
            self._hide_ball()
        if self._phase == 'RESET' and self._state in ('SCANNING', 'APPROACHING',
                                                      'GEOFENCE_SEARCH'):
            self._phase = 'PLAYING'
        if self._phase != 'PLAYING':
            self._next_round()

        p = self._pose.position
        forward, left = ball_in_body(p.x, p.y, self._yaw(), *self._ball) \
            if self._ball else (0.0, 0.0)
        seen = self._ball is not None and visible(forward, left)
        self._detected.publish(Bool(data=seen))
        if seen:
            msg = PointStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.point.x = -left         # camera optical frame: x right, z forward
            msg.point.z = forward
            self._position.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(FetchGame())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
