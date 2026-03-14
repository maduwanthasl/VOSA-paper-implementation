#!/usr/bin/env python3
"""
VOSA Gripper Controller for Kinova Mico

Receives gripper commands from the VOSA state machine and sends them
to the Mico via the bridge infrastructure.

The Mico gripper is controlled via twist_to_kinova.py in the Noetic container,
which converts gripper commands to kinova_msgs/PoseVelocity.

Input: /vosa/gripper_cmd (std_msgs/Float64) — 0.0=open, 1.0=closed
Output: /mico/gripper_cmd (std_msgs/Float64) — passed through to bridge
"""

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64


class GripperController(Node):

    def __init__(self):
        super().__init__('vosa_gripper_controller')

        self.declare_parameter('input_topic', '/vosa/gripper_cmd')
        self.declare_parameter('output_topic', '/mico/gripper_cmd')
        self.declare_parameter('close_value', 0.65)
        self.declare_parameter('open_value', 0.0)

        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value

        self.close_val = self.get_parameter('close_value').value
        self.open_val = self.get_parameter('open_value').value

        self.gripper_sub = self.create_subscription(
            Float64, input_topic,
            self.gripper_callback, 10)

        self.gripper_pub = self.create_publisher(
            Float64, output_topic, 10)

        self.gripper_closed = False
        self.get_logger().info(
            f'Gripper Controller: {input_topic} → {output_topic}, '
            f'close={self.close_val}, open={self.open_val}')

    def gripper_callback(self, msg: Float64):
        """Translate normalized gripper command to Mico values."""
        # Map: 0.0 = open, 1.0 = fully closed
        value = self.open_val + msg.data * (self.close_val - self.open_val)
        value = max(self.open_val, min(value, self.close_val))

        out = Float64()
        out.data = value
        self.gripper_pub.publish(out)

        new_state = value > (self.close_val * 0.5)
        if new_state != self.gripper_closed:
            self.gripper_closed = new_state
            state_str = 'CLOSED' if new_state else 'OPEN'
            self.get_logger().info(f'Gripper → {state_str} (value={value:.2f})')


def main(args=None):
    rclpy.init(args=args)
    node = GripperController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
