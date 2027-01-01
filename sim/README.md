# Simulation (SITL)

Runs a simulated skid-steer ArduRover with a circle fence, so the app can be tested without the flight controller.

| File | Description |
|---|---|
| `start.sh` | Starts ArduRover SITL (`rover-skid`), MAVLink on `tcp:127.0.0.1:5760` |
| `fence.parm` | Fence settings: circle, 22 m radius, 2 m margin |

It needs a built ArduPilot checkout:

```bash
./waf configure --board sitl && ./waf rover   # in the ArduPilot folder
```

Then, from this repository:

```bash
sim/start.sh
ros2 launch mavros apm.launch namespace:=mavros fcu_url:=tcp://127.0.0.1:5760   # second terminal
```

| Variable | Default | Description |
|---|---|---|
| `ARDUPILOT` | `~/ardupilot` | ArduPilot checkout |
| `SITL_DIR` | `~/sitl-rover` | Saved parameters and logs |

Saved parameters take priority over `fence.parm`. After editing it, delete `eeprom.bin` in `SITL_DIR`.

The simulator has no camera, so publish `/ball_tracker/ball_detected` yourself to stand in for the detector.
