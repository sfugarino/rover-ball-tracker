"""Unit tests for RoverControllerNode — TESTPLAN.md sections 1.2, 1.3, 1.4."""
import math

import pytest

from rover_ball_tracker.rover_controller_node import RoverControllerNode


@pytest.fixture
def node():
    return RoverControllerNode()


class FakeMavState:
    def __init__(self, mode='', armed=False):
        self.mode = mode
        self.armed = armed


def lanes(waypoints):
    """Group a flat waypoint list into (northing, [x...]) lanes for assertions."""
    grouped = []
    for x, y in waypoints:
        if grouped and grouped[-1][0] == y:
            grouped[-1][1].append(x)
        else:
            grouped.append((y, [x]))
    return grouped


class TestInitGeofenceWaypoints:

    def test_standard_20x20_area(self, node):
        node.set_parameter('geofence_north_m', 10.0)
        node.set_parameter('geofence_south_m', -10.0)
        node.set_parameter('geofence_east_m', 10.0)
        node.set_parameter('geofence_west_m', -10.0)
        node.set_parameter('geofence_lane_spacing_m', 2.0)

        node._init_geofence_waypoints()

        assert len(node._geofence_waypoints) == 22
        grouped = lanes(node._geofence_waypoints)
        assert grouped[0][1] == [-10.0, 10.0]   # first lane goes west -> east
        assert grouped[1][1] == [10.0, -10.0]   # second lane goes east -> west

    def test_asymmetric_area_lawnmower_order(self, node):
        node.set_parameter('geofence_north_m', 5.0)
        node.set_parameter('geofence_south_m', -15.0)
        node.set_parameter('geofence_east_m', 8.0)
        node.set_parameter('geofence_west_m', -2.0)
        node.set_parameter('geofence_lane_spacing_m', 2.0)

        node._init_geofence_waypoints()

        waypoints = node._geofence_waypoints
        assert waypoints[0] == (-2.0, -15.0)
        assert waypoints[-1][1] <= 5.0 + 1e-6

    def test_lane_spacing_equals_height(self, node):
        node.set_parameter('geofence_north_m', 2.0)
        node.set_parameter('geofence_south_m', -2.0)
        node.set_parameter('geofence_east_m', 5.0)
        node.set_parameter('geofence_west_m', -5.0)
        node.set_parameter('geofence_lane_spacing_m', 4.0)

        node._init_geofence_waypoints()

        assert len(node._geofence_waypoints) == 4

    def test_fence_bounds_from_fc_take_priority_over_params(self, node):
        node.set_parameter('geofence_north_m', 10.0)
        node.set_parameter('geofence_south_m', -10.0)
        node.set_parameter('geofence_east_m', 10.0)
        node.set_parameter('geofence_west_m', -10.0)
        node._fence_bounds = {'north': 15.0, 'south': -15.0, 'east': 15.0, 'west': -15.0}

        node._init_geofence_waypoints()

        xs = [x for x, _ in node._geofence_waypoints]
        ys = [y for _, y in node._geofence_waypoints]
        assert max(xs) == 15.0
        assert min(xs) == -15.0
        assert max(ys) == 15.0
        assert min(ys) == -15.0


class TestWrapAngle:

    def test_no_wrap_needed(self):
        assert RoverControllerNode._wrap_angle(1.0) == pytest.approx(1.0)

    def test_wraps_positive_overflow(self):
        result = RoverControllerNode._wrap_angle(math.pi + 0.1)
        assert result == pytest.approx(-(math.pi - 0.1))

    def test_wraps_negative_overflow(self):
        result = RoverControllerNode._wrap_angle(-(math.pi + 0.1))
        assert result == pytest.approx(math.pi - 0.1)

    def test_zero(self):
        assert RoverControllerNode._wrap_angle(0.0) == pytest.approx(0.0)

    def test_exactly_pi(self):
        assert RoverControllerNode._wrap_angle(math.pi) == pytest.approx(math.pi)


class TestIsActivated:

    def test_nominal_activation(self, node):
        state = FakeMavState(mode='GUIDED', armed=True)
        assert node._is_activated(state) is True

    def test_wrong_mode(self, node):
        state = FakeMavState(mode='HOLD', armed=True)
        assert node._is_activated(state) is False

    def test_correct_mode_disarmed(self, node):
        state = FakeMavState(mode='GUIDED', armed=False)
        assert node._is_activated(state) is False

    def test_no_state_yet(self, node):
        assert node._is_activated(None) is False

    def test_custom_activation_mode_param(self, node):
        node.set_parameter('activation_mode', 'AUTO')
        state = FakeMavState(mode='AUTO', armed=True)
        assert node._is_activated(state) is True


# ---------------------------------------------------------------------------
# Helpers for the behavioural tests below
# ---------------------------------------------------------------------------

class Clock:
    def __init__(self):
        self.t = 100.0


@pytest.fixture
def clock(node):
    c = Clock()
    node._now = lambda: c.t
    return c


def make_ball(x, z, y=0.0):
    from geometry_msgs.msg import PointStamped
    p = PointStamped()
    p.point.x, p.point.y, p.point.z = x, y, z
    return p


def give_ball(node, clock, x, z):
    node._ball_detected = True
    node._ball_position = make_ball(x, z)
    node._ball_position_time_s = clock.t


def last_cmd(node):
    return node._cmd_vel_pub.messages[-1].twist


def set_yaw(node, clock, yaw):
    from geometry_msgs.msg import PoseStamped
    p = PoseStamped()
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    node._pose_cb(p)


class TestApproach:

    def test_ball_on_right_turns_right(self, node, clock):
        node._set_state(node._state.__class__.APPROACHING)
        give_ball(node, clock, x=1.0, z=3.0)
        node._handle_approaching()
        assert last_cmd(node).angular.z < 0.0      # FLU: right turn = negative
        assert last_cmd(node).linear.x > 0.0

    def test_ball_on_left_turns_left(self, node, clock):
        node._set_state(node._state.__class__.APPROACHING)
        give_ball(node, clock, x=-1.0, z=3.0)
        node._handle_approaching()
        assert last_cmd(node).angular.z > 0.0

    def test_camera_yaw_offset_compensated(self, node, clock):
        # Camera turned 0.5 rad left; ball dead ahead of the camera is
        # therefore 0.5 rad to the left of the rover.
        node.set_parameter('camera_mount_yaw_rad', 0.5)
        f, l = node._ball_in_body(make_ball(0.0, 2.0))
        assert math.atan2(l, f) == pytest.approx(0.5)

    def test_camera_pitch_foreshortens_range(self, node, clock):
        node.set_parameter('camera_mount_pitch_rad', math.radians(30))
        f, l = node._ball_in_body(make_ball(0.0, 2.0))
        assert f == pytest.approx(2.0 * math.cos(math.radians(30)))
        assert l == pytest.approx(0.0)

    def test_camera_offset_applied(self, node, clock):
        node.set_parameter('camera_mount_x_m', 0.3)
        node.set_parameter('camera_mount_y_m', -0.1)
        f, l = node._ball_in_body(make_ball(0.0, 2.0))
        assert (f, l) == (pytest.approx(2.3), pytest.approx(-0.1))

    def test_stale_position_is_not_driven_on(self, node, clock):
        node._set_state(node._state.__class__.APPROACHING)
        give_ball(node, clock, x=0.0, z=3.0)
        clock.t += 1.0   # position now older than ball_lost_timeout_s? (2 s) no
        assert node._ball_valid()
        clock.t += 5.0
        assert not node._ball_valid()

    def test_detected_without_position_does_not_stall(self, node, clock):
        S = node._state.__class__
        node._set_state(S.APPROACHING)
        node._ball_detected = True          # flag true, but no position ever
        node._handle_approaching()
        assert last_cmd(node).linear.x == 0.0       # holds still
        assert node._state is S.APPROACHING         # grace period
        clock.t += 3.0
        node._handle_approaching()
        assert node._state is S.SCANNING            # recovers

    def test_arrival(self, node, clock):
        S = node._state.__class__
        node._set_state(S.APPROACHING)
        give_ball(node, clock, x=0.0, z=0.3)
        node._handle_approaching()
        assert node._state is S.ARRIVED


class TestScan:

    def test_scan_ends_on_swept_angle_not_time(self, node, clock):
        S = node._state.__class__
        node._set_state(S.SCANNING)
        set_yaw(node, clock, 0.0)
        # Spin 0.3 rad per tick; far less than scan_timeout_s elapsed.
        yaw = 0.0
        for _ in range(30):
            clock.t += 0.1
            yaw = node._wrap_angle(yaw + 0.3)
            set_yaw(node, clock, yaw)
            node._handle_scanning()
            if node._state is not S.SCANNING:
                break
        assert node._state is S.GEOFENCE_SEARCH
        assert node._scan_angle_rad >= 2 * math.pi

    def test_scan_open_loop_without_pose_uses_timeout_backstop(self, node, clock):
        S = node._state.__class__
        node._set_state(S.SCANNING)
        node._handle_scanning()
        clock.t += node.get_parameter('scan_timeout_s').value + 0.1
        node._handle_scanning()
        assert node._state is S.GEOFENCE_SEARCH

    def test_default_timeout_allows_a_full_rotation(self, node):
        need = (node.get_parameter('scan_rotation_rad').value
                / node.get_parameter('scan_angular_speed').value)
        assert node.get_parameter('scan_timeout_s').value > need


class TestFaults:

    def test_connection_loss_enters_error_and_stops(self, node, clock):
        S = node._state.__class__
        st = FakeMavState('GUIDED', True)
        st.connected = False
        node._mav_state = st
        node._mav_state_time_s = clock.t
        node._fence_initialized = True
        node._control_loop()
        assert node._state is S.ERROR
        assert last_cmd(node).linear.x == 0.0

    def test_stale_pose_during_search_is_error(self, node, clock):
        S = node._state.__class__
        node._mav_state = FakeMavState('GUIDED', True)
        node._mav_state_time_s = clock.t
        node._set_state(S.GEOFENCE_SEARCH)
        node._geofence_waypoints = [(5.0, 5.0)]
        set_yaw(node, clock, 0.0)
        clock.t += 10.0
        node._mav_state_time_s = clock.t
        node._control_loop()
        assert node._state is S.ERROR

    def test_error_clears_on_deactivation(self, node, clock):
        S = node._state.__class__
        node._set_state(S.ERROR)
        node._mav_state = FakeMavState('HOLD', True)
        node._mav_state_time_s = clock.t
        node._control_loop()
        assert node._state is S.IDLE


class TestCircleFence:

    def test_all_waypoints_inside_circle_minus_margin(self, node):
        node._fence_radius_m = 10.0
        node._fence_bounds = {'north': 10.0, 'south': -10.0,
                              'east': 10.0, 'west': -10.0}
        node.set_parameter('geofence_margin_m', 1.0)
        node._init_geofence_waypoints()
        assert node._geofence_waypoints
        for x, y in node._geofence_waypoints:
            assert math.hypot(x, y) <= 9.0 + 1e-6

    def test_margin_larger_than_radius_gives_no_path(self, node):
        node._fence_radius_m = 0.5
        node._fence_bounds = {'north': 1.0, 'south': -1.0, 'east': 1.0, 'west': -1.0}
        node._init_geofence_waypoints()
        assert node._geofence_waypoints == []

    def test_leaving_circle_is_error(self, node, clock):
        S = node._state.__class__
        node._mav_state = FakeMavState('GUIDED', True)
        node._mav_state_time_s = clock.t
        node._fence_radius_m = 5.0
        node._geofence_waypoints = [(1.0, 1.0)]
        node._set_state(S.GEOFENCE_SEARCH)
        from geometry_msgs.msg import PoseStamped
        p = PoseStamped()
        p.pose.position.x = 8.0
        node._pose_cb(p)
        node._handle_geofence_search()
        assert node._state is S.ERROR


class TestShutdownStop:

    def test_main_publishes_zero_velocity_on_exit(self, monkeypatch):
        import rover_ball_tracker.rover_controller_node as mod
        made = []
        orig = mod.RoverControllerNode

        def factory():
            n = orig()
            made.append(n)
            return n
        monkeypatch.setattr(mod, 'RoverControllerNode', factory)
        mod.main()
        msgs = made[0]._cmd_vel_pub.messages
        assert msgs and msgs[-1].twist.linear.x == 0.0
