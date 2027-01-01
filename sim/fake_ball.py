#!/usr/bin/env python3
"""Stand in for the ball detector in the simulator, which has no camera.

distance 0 means "no ball"; anything larger is a ball that far straight ahead:
    ros2 param set /fake_ball distance 5.0
"""
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from std_msgs.msg import Bool


class FakeBall(Node):

    def __init__(self):
        super().__init__('fake_ball')
        self.declare_parameter('distance', 0.0)
        self._detected = self.create_publisher(Bool, '/ball_tracker/ball_detected', 10)
        self._position = self.create_publisher(PointStamped, '/ball_tracker/ball_position', 10)
        self.create_timer(0.1, self._publish)

    def _publish(self):
        distance = self.get_parameter('distance').value
        self._detected.publish(Bool(data=distance > 0.0))
        if distance > 0.0:
            msg = PointStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.point.z = distance     # camera optical frame: z is forward
            self._position.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(FakeBall())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
