# Tests

Unit tests for the detectors, the rover controller and the simulator game. They do not need ROS2, a camera or a model file: [`conftest.py`](conftest.py) provides stand-ins for the ROS2 modules.

They need `pytest`, NumPy and OpenCV. From the repository root:

```bash
python3 -m pytest tests
```

| File | Covers |
|---|---|
| `test_ball_detector.py` | HSV detection, depth sampling and 3D position |
| `test_rover_controller.py` | State machine, activation, geofence and safety stops |
| `test_model_ball_detector.py` | YOLO ONNX pre- and post-processing |
| `test_tf_ball_detector.py` | TensorFlow detector post-processing |
| `test_fetch_game.py` | The simulator's fetch game: ball geometry, and never restarting a stopped rover |

See [TESTPLAN.md](../TESTPLAN.md) for the integration, simulator and field tests.
