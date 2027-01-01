# Launch files

[`ball_tracker.launch.py`](ball_tracker.launch.py) starts the ball detector and the rover controller.

| Argument | Default | Description |
|---|---|---|
| `detector` | `hsv` | `hsv` (colour), `model` (YOLO ONNX) or `tf` (TensorFlow) |
| `params_file` | installed `config/params.yaml` | Parameter file used by both nodes |

```bash
ros2 launch rover_ball_tracker ball_tracker.launch.py detector:=model
```

It does not start MAVROS or the RealSense camera. See [Running](../README.md#running) for those commands.
