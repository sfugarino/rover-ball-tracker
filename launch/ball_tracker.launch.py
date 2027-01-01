import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('rover_ball_tracker')
    default_params = os.path.join(pkg_share, 'config', 'params.yaml')

    params_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Full path to the ROS2 parameter file to use for all nodes',
    )

    detector_arg = DeclareLaunchArgument(
        'detector',
        default_value='hsv',
        choices=['hsv', 'model', 'tf'],
        description="Ball detector: 'hsv' (colour), 'model' (YOLO ONNX) or 'tf' (TensorFlow)",
    )

    params_file = LaunchConfiguration('params_file')
    detector = LaunchConfiguration('detector')

    ball_detector_node = Node(
        package='rover_ball_tracker',
        executable='ball_detector',
        name='ball_detector',
        parameters=[params_file],
        output='screen',
        emulate_tty=True,
        condition=IfCondition(PythonExpression(["'", detector, "' == 'hsv'"])),
    )

    model_detector_node = Node(
        package='rover_ball_tracker',
        executable='ball_detector_model',
        name='ball_detector',
        parameters=[params_file],
        output='screen',
        emulate_tty=True,
        condition=IfCondition(PythonExpression(["'", detector, "' == 'model'"])),
    )

    tf_detector_node = Node(
        package='rover_ball_tracker',
        executable='ball_detector_tf',
        name='ball_detector',
        parameters=[params_file],
        output='screen',
        emulate_tty=True,
        condition=IfCondition(PythonExpression(["'", detector, "' == 'tf'"])),
    )

    rover_controller_node = Node(
        package='rover_ball_tracker',
        executable='rover_controller',
        name='rover_controller',
        parameters=[params_file],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([
        params_arg,
        detector_arg,
        LogInfo(msg=['Using params file: ', params_file]),
        ball_detector_node,
        model_detector_node,
        tf_detector_node,
        rover_controller_node,
    ])
