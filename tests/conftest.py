"""
Stubs out rclpy / cv_bridge / mavros_msgs / message packages so that
rover_ball_tracker's node modules can be imported and unit-tested without a
ROS2 install, per TESTPLAN.md ("Unit | ... — no ROS2 required").
"""
import sys
import types
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


def _module(name):
    mod = sys.modules.get(name)
    if mod is None:
        mod = types.ModuleType(name)
        sys.modules[name] = mod
    return mod


class Header:
    def __init__(self):
        self.stamp = None
        self.frame_id = ''


class _Point:
    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0


class _Quaternion:
    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.w = 1.0


class _Vector3:
    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0


class PointStamped:
    def __init__(self):
        self.header = Header()
        self.point = _Point()


class _Pose:
    def __init__(self):
        self.position = _Point()
        self.orientation = _Quaternion()


class PoseStamped:
    def __init__(self):
        self.header = Header()
        self.pose = _Pose()


class _Twist:
    def __init__(self):
        self.linear = _Vector3()
        self.angular = _Vector3()


class TwistStamped:
    def __init__(self):
        self.header = Header()
        self.twist = _Twist()


class Bool:
    def __init__(self, data=False):
        self.data = data


class String:
    def __init__(self, data=''):
        self.data = data


class Image:
    def __init__(self):
        self.header = Header()
        self.encoding = ''
        self.cv_array = None


class CameraInfo:
    def __init__(self):
        self.header = Header()
        self.k = [0.0] * 9


class CvBridge:
    def imgmsg_to_cv2(self, msg, desired_encoding=None):
        if isinstance(msg, np.ndarray):
            return msg
        if hasattr(msg, 'cv_array') and msg.cv_array is not None:
            return msg.cv_array
        raise TypeError('unsupported fake image message')

    def cv2_to_imgmsg(self, array, encoding='bgr8'):
        img = Image()
        img.encoding = encoding
        img.cv_array = array
        return img


class MavState:
    def __init__(self):
        self.mode = ''
        self.armed = False


class StreamRateRequest:
    pass


class StreamRate:
    Request = StreamRateRequest


class ReliabilityPolicy:
    BEST_EFFORT = 1
    RELIABLE = 2


class HistoryPolicy:
    KEEP_LAST = 1
    KEEP_ALL = 2


class QoSProfile:
    def __init__(self, **kwargs):
        for key, value in kwargs.items():
            setattr(self, key, value)


class _Parameter:
    def __init__(self, value):
        self.value = value


class _Logger:
    def info(self, *args, **kwargs):
        pass

    def warn(self, *args, **kwargs):
        pass

    def error(self, *args, **kwargs):
        pass


class _FakePublisher:
    def __init__(self, topic):
        self.topic = topic
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class _FakeFuture:
    def __init__(self):
        self._result = None
        self._callback = None

    def add_done_callback(self, callback):
        self._callback = callback

    def set_result(self, result):
        self._result = result
        if self._callback is not None:
            self._callback(self)

    def set_exception(self, exc):
        self._result = exc
        if self._callback is not None:
            self._callback(self)

    def result(self):
        if isinstance(self._result, BaseException):
            raise self._result
        return self._result


class _FakeClient:
    def __init__(self, name):
        self.name = name
        self.ready = False

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        return _FakeFuture()


class _FakeTime:
    nanoseconds = 0

    def to_msg(self):
        return None


class _FakeClock:
    def now(self):
        return _FakeTime()


class Node:
    def __init__(self, name):
        self._node_name = name
        self._parameters = {}
        self._publishers = {}

    def declare_parameter(self, name, default_value):
        if name not in self._parameters:
            self._parameters[name] = _Parameter(default_value)
        return self._parameters[name]

    def get_parameter(self, name):
        return self._parameters[name]

    def set_parameter(self, name, value):
        self._parameters[name].value = value

    def get_logger(self):
        return _Logger()

    def create_subscription(self, msg_type, topic, callback, qos_profile=10):
        return None

    def create_publisher(self, msg_type, topic, qos_profile=10):
        pub = _FakePublisher(topic)
        self._publishers[topic] = pub
        return pub

    def create_timer(self, period_s, callback):
        return None

    def create_client(self, srv_type, name):
        return _FakeClient(name)

    def get_clock(self):
        return _FakeClock()

    def destroy_node(self):
        pass


class _Bag:
    def __init__(self, **kwargs):
        self.__dict__.update(kwargs)


class ParameterType:
    PARAMETER_NOT_SET = 0
    PARAMETER_INTEGER = 2
    PARAMETER_DOUBLE = 3
    PARAMETER_STRING = 4


class SetMode:
    Request = _Bag


class GetParameters:
    Request = _Bag


class SetParameters:
    Request = _Bag


def install():
    rclpy_mod = _module('rclpy')
    rclpy_mod.init = lambda args=None: None
    rclpy_mod.spin = lambda node: None
    rclpy_mod.try_shutdown = lambda: None

    node_mod = _module('rclpy.node')
    node_mod.Node = Node
    rclpy_mod.node = node_mod

    qos_mod = _module('rclpy.qos')
    qos_mod.QoSProfile = QoSProfile
    qos_mod.ReliabilityPolicy = ReliabilityPolicy
    qos_mod.HistoryPolicy = HistoryPolicy
    rclpy_mod.qos = qos_mod

    executors_mod = _module('rclpy.executors')
    executors_mod.ExternalShutdownException = type(
        'ExternalShutdownException', (Exception,), {})
    rclpy_mod.executors = executors_mod

    cv_bridge_mod = _module('cv_bridge')
    cv_bridge_mod.CvBridge = CvBridge

    geom_mod = _module('geometry_msgs')
    geom_msg_mod = _module('geometry_msgs.msg')
    geom_msg_mod.PointStamped = PointStamped
    geom_msg_mod.PoseStamped = PoseStamped
    geom_msg_mod.TwistStamped = TwistStamped
    geom_mod.msg = geom_msg_mod

    sensor_mod = _module('sensor_msgs')
    sensor_msg_mod = _module('sensor_msgs.msg')
    sensor_msg_mod.Image = Image
    sensor_msg_mod.CameraInfo = CameraInfo
    sensor_mod.msg = sensor_msg_mod

    std_mod = _module('std_msgs')
    std_msg_mod = _module('std_msgs.msg')
    std_msg_mod.Bool = Bool
    std_msg_mod.String = String
    std_mod.msg = std_msg_mod

    rcl_msg_mod = _module('rcl_interfaces.msg')
    rcl_msg_mod.Parameter = _Bag
    rcl_msg_mod.ParameterValue = _Bag
    rcl_msg_mod.ParameterType = ParameterType
    rcl_srv_mod = _module('rcl_interfaces.srv')
    rcl_srv_mod.SetParameters = SetParameters
    rcl_srv_mod.GetParameters = GetParameters
    rcl_mod = _module('rcl_interfaces')
    rcl_mod.msg = rcl_msg_mod
    rcl_mod.srv = rcl_srv_mod

    mavros_mod = _module('mavros_msgs')
    mavros_msg_mod = _module('mavros_msgs.msg')
    mavros_msg_mod.State = MavState
    mavros_mod.msg = mavros_msg_mod

    mavros_srv_mod = _module('mavros_msgs.srv')
    mavros_srv_mod.StreamRate = StreamRate
    mavros_srv_mod.SetMode = SetMode
    mavros_mod.srv = mavros_srv_mod


install()
