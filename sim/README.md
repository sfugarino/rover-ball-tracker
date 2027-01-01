# Simulation (SITL)

Run the rover controller against a simulated skid-steer ArduRover, with no flight controller, camera or rover. SITL (Software In The Loop) is the real ArduPilot firmware running on your computer.

| File | Description |
|---|---|
| [`start.sh`](start.sh) | Starts ArduRover SITL (`rover-skid`), MAVLink on `tcp:127.0.0.1:5760` |
| [`fence.parm`](fence.parm) | Fence settings: circle, 22 m radius, 2 m margin |
| [`fake_ball.py`](fake_ball.py) | Stands in for the ball detector |
| [`fetch_game.py`](fetch_game.py) | Plays fetch: a ball at a fixed spot that moves after each catch |

## Requirements

- ROS2 Jazzy and MAVROS (see [Installation](../README.md#installation))
- An ArduPilot checkout in `~/ardupilot`, built for the simulator:

```bash
cd ~/ardupilot
./waf configure --board sitl
./waf rover
```

## Run it

Use four terminals, each in the root of this repository. In terminals 2, 3 and 4, first run `source /opt/ros/jazzy/setup.bash`.

**1. Simulator**

```bash
sim/start.sh
```

It waits until MAVROS connects.

**2. MAVROS**

```bash
ros2 launch mavros apm.launch namespace:=mavros fcu_url:=tcp://127.0.0.1:5760
```

**3. Rover controller**

```bash
/usr/bin/python3 -c 'from rover_ball_tracker.rover_controller_node import main; main()' \
  --ros-args --params-file config/params.yaml
```

This runs straight from the source folder, without building the package.

**4. Fake ball**, then the commands below

```bash
/usr/bin/python3 sim/fake_ball.py &
```

## Drive it

In terminal 4. The simulator needs up to a minute after starting before it accepts these. Repeat each until it replies `mode_sent=True` or `success=True`.

```bash
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: GUIDED}"
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: true}"
```

The rover now turns on the spot, looking for the ball. Then show it one:

```bash
ros2 param set /fake_ball distance 5.0    # ball 5 m ahead: it drives forward
ros2 param set /fake_ball distance 0.5    # within arrived_distance_m: it stops
```

Stop it:

```bash
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: HOLD}"
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: false}"
kill %1    # the fake ball
```

Press Ctrl+C in the other terminals. The controller may print an `ExternalShutdownException` traceback as it exits; it is harmless.

## Play fetch

Start terminals 1–3 as above. Instead of the fake ball, run in terminal 4:

```bash
/usr/bin/python3 sim/fetch_game.py
```

When it says the simulator is found, switch to GUIDED and arm from another terminal (the two commands under [Drive it](#drive-it)). The rover looks for the ball, drives to it, and stops. The game prints your score, switches to HOLD, moves the ball and switches back to GUIDED.

- **Stop it** by pressing Ctrl+C in the game's terminal first, then switching to HOLD and disarming. If you switch to HOLD while the game is between rounds, it can't tell that from its own HOLD and switches back to GUIDED.
- **Hide the ball farther away** with `--ros-args -p max_jump_m:=15.0` (default 7). It is only seen within 8 m and 35° either side of straight ahead, so a far ball can start the search pattern, which takes a long time on a field this size.
- **Watch on a map** by connecting a ground station to `tcp:127.0.0.1:5762`. It shows the rover, not the ball; the game prints where the ball is.
- **Simulator only.** The game changes flight modes, so it does nothing unless the flight controller is SITL. It never arms the rover.

## Watch it

```bash
ros2 topic echo /ball_tracker/controller_state
ros2 topic echo /mavros/local_position/pose --qos-reliability best_effort
```

The controller's terminal also logs each state change and why it is waiting.

## Things to know

- **The fake ball doesn't get closer.** It is always the distance you set, straight ahead. The rover keeps driving until you change it, or it reaches the fence and stops as `STALLED` or `ERROR`.
- **To try the search pattern,** leave the distance at `0`. After a full turn the rover drives the lanes and ends in `NOT_FOUND`.
- **After `ARRIVED`, `NOT_FOUND`, `STALLED` or `ERROR`,** switch to `HOLD` and back to `GUIDED` to start again.
- **Run only one ball source:** the fake ball, the fetch game or a real detector. Two publishers on the same topics would contradict each other.

## Settings

| Variable | Default | Description |
|---|---|---|
| `ARDUPILOT` | `~/ardupilot` | ArduPilot checkout |
| `SITL_DIR` | `~/sitl-rover` | Where saved parameters and logs go |

Saved parameters take priority over `fence.parm`. After editing it, delete `eeprom.bin` in `SITL_DIR`. Extra arguments to `start.sh` are passed on to ArduRover.
