# rover_ball_tracker package

The Python source for the ROS2 nodes.

| File or folder | Executable | Description |
|---|---|---|
| `ball_detector_node.py` | `ball_detector` | Finds the ball by HSV colour and publishes its 3D position |
| `rover_controller_node.py` | `rover_controller` | State machine and MAVROS interface |
| [`ml/`](ml/README.md) | `ball_detector_model` | YOLO ONNX detector |
| [`tf_model/`](tf_model/README.md) | `ball_detector_tf` | TensorFlow detector |

The three detectors publish the same topics, so run only one at a time. Topics, services and the state machine are described in the [main README](../README.md#ros2-interface).
