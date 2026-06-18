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
