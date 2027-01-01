# Launch files

[`ball_tracker.launch.py`](ball_tracker.launch.py) starts the two nodes of the app with one command: a ball detector and the rover controller.

## Usage

Build the package first, then:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch rover_ball_tracker ball_tracker.launch.py
```

The TensorFlow detector also needs TensorFlow installed; see its [README](../rover_ball_tracker/tf_model/README.md).

The launch file does **not** start MAVROS or the RealSense camera. Start those in their own terminals; the commands are under [Running](../README.md#running).

## Arguments

| Argument | Default | Description |
|---|---|---|
| `detector` | `hsv` | Which ball detector to start: `hsv`, `model` or `tf` |
| `params_file` | installed `config/params.yaml` | Parameter file given to both nodes. Use a full path |

Arguments are written as `name:=value`:

```bash
ros2 launch rover_ball_tracker ball_tracker.launch.py detector:=model
ros2 launch rover_ball_tracker ball_tracker.launch.py params_file:=/path/to/my_params.yaml
ros2 launch rover_ball_tracker ball_tracker.launch.py --show-args   # list the arguments
```

## What it starts

| `detector:=` | Executable | Node name |
|---|---|---|
| `hsv` | `ball_detector` | `/ball_detector` |
| `model` | `ball_detector_model` | `/ball_detector` |
| `tf` | `ball_detector_tf` | `/ball_detector` |
| any | `rover_controller` | `/rover_controller` |

The rover controller always starts, along with exactly one detector.

## How the script works

`ros2 launch` calls `generate_launch_description()`, which returns the list of things to do:

1. **Find the default parameters.** `get_package_share_directory` locates the installed package, and the script points at `config/params.yaml` inside it.
2. **Declare the arguments.** `DeclareLaunchArgument` defines `params_file` and `detector`, with their defaults.
3. **Log the parameter file.** `LogInfo` prints which file is in use.
4. **Define three detector nodes, one per choice.** Each has an `IfCondition` that compares `detector` with its own name, so only the matching node starts.
5. **Define the rover controller**, with no condition.

All three detectors are given the node name `ball_detector`. This way they read the same `ball_detector:` section of the parameter file, and the rest of the system doesn't need to know which one is running.

Every node uses `output='screen'`, which shows its log in the terminal, and `emulate_tty=True`, which keeps the log colours.

## Things to watch

- **A misspelled `detector` value gives no error.** None of the conditions match, so no detector starts. The rover controller stays still and, once activated, logs that it is waiting for the ball detector.
- **`model` and `tf` need a model.** Set `model_path` or `tf_model_dir` in the parameter file. They are parameters, not launch arguments.
- **Edits need a rebuild.** The launch file and `params.yaml` are read from the installed package. After changing either, run `colcon build --packages-select rover_ball_tracker`.
- **Your own parameter file replaces the default one.** The two are not merged: anything you leave out takes the default written in the code. Starting from a copy of [`params.yaml`](../config/params.yaml) avoids surprises. All settings are explained in the [config README](../config/README.md).
- **Nodes are not restarted if they exit.** Check the terminal for errors, then press Ctrl+C and launch again.
