# Configuration

[`params.yaml`](params.yaml) holds every tunable parameter, with comments, for the `ball_detector` and `rover_controller` nodes.

The launch file uses the **installed** copy of this file. After editing it, rebuild:

```bash
colcon build --packages-select rover_ball_tracker
```

Or pass a file directly, with no rebuild:

```bash
ros2 launch rover_ball_tracker ball_tracker.launch.py params_file:=/path/to/params.yaml
```

The most common settings are summarised under [Key Parameters](../README.md#key-parameters) in the main README.
