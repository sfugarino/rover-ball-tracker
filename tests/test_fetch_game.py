"""Geometry and safety of the simulator's fetch game (sim/fetch_game.py)."""
import math
import os
import random
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'sim'))

from fetch_game import (MIN_JUMP_M, FetchGame, MavState, ball_in_body,  # noqa: E402
                        new_spot, visible)


@pytest.mark.parametrize('yaw', [0.0, math.pi / 2, math.pi, -2.0])
def test_ball_ahead_and_left_at_any_heading(yaw):
    ahead = (1.0 + 4 * math.cos(yaw), 2.0 + 4 * math.sin(yaw))
    assert ball_in_body(1.0, 2.0, yaw, *ahead) == pytest.approx((4.0, 0.0), abs=1e-9)
    left = (1.0 - 4 * math.sin(yaw), 2.0 + 4 * math.cos(yaw))
    assert ball_in_body(1.0, 2.0, yaw, *left) == pytest.approx((0.0, 4.0), abs=1e-9)


def test_visible_only_in_front_and_in_range():
    assert visible(5.0, 0.0)
    assert visible(5.0, -2.0)
    assert not visible(-5.0, 0.0)     # behind
    assert not visible(0.0, 5.0)      # off to the side
    assert not visible(9.0, 0.0)      # too far
    assert not visible(0.1, 0.0)      # too close


def test_new_spot_stays_in_the_field_and_away_from_the_rover():
    rng = random.Random(1)
    for _ in range(500):
        x, y = new_spot(15.0, 0.0, 7.0, 18.0, rng)
        assert math.hypot(x, y) <= 18.0
        assert MIN_JUMP_M - 1e-9 <= math.hypot(x - 15.0, y) <= 7.0 + 1e-9


def test_new_spot_brings_a_stray_rover_home():
    assert new_spot(100.0, 0.0, 7.0, 18.0) == (0.0, 0.0)


@pytest.mark.parametrize('mode, armed', [('HOLD', True), ('MANUAL', True),
                                         ('GUIDED', False)])
def test_never_restarts_a_rover_someone_stopped(mode, armed):
    game = FetchGame()
    game.set_parameter('celebrate_s', 0.0)
    asked = []
    game._set_mode = asked.append
    game._phase = 'CELEBRATE'
    game._mav = MavState()
    game._mav.mode, game._mav.armed = mode, armed
    game._next_round()
    assert asked == []
    assert game._phase == 'PLAYING'
