#!/usr/bin/env python3
"""
VOSA Arbitration Node

Combines intent scores with human input to produce blended velocity commands.
This is the central control node implementing VOSA's shared autonomy loop.

Data flow:
    /vosa/intent_scores → (this node) → /vosa/cmd_vel

Reference: VOSA main loop in pick_and_place_vision.py
"""

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from geometry_msgs.msg import Twist, Vector3
from sensor_msgs.msg import Joy
from std_msgs.msg import Float32, String

from vosa_interfaces.msg import IntentScoreArray, ArbitrationState
from vosa_arbitration.blending import blend_inputs, compute_input_magnitude


class ArbitrationNode(Node):
    """
    Reads intent scores and produces blended velocity commands.
    """

    def __init__(self):
        super().__init__('vosa_arbitration')

        # Parameters
        self.declare_parameter('control_rate', 50.0)        # Hz
        self.declare_parameter('speed_scale', 0.5)          # VOSA default
        self.declare_parameter('max_linear_vel', 0.30)      # m/s
        self.declare_parameter('max_angular_vel', 1.0)      # rad/s
        self.declare_parameter('alpha_min', 0.0)
        self.declare_parameter('alpha_max', 0.8)
        self.declare_parameter('no_input_timeout', 0.2)     # seconds
        # Joystick mapping (same as intent node)
        self.declare_parameter('joy_axis_x', 0)
        self.declare_parameter('joy_axis_y', 1)
        self.declare_parameter('joy_axis_z', 2)
        self.declare_parameter('joy_scale_x', 0.30)
        self.declare_parameter('joy_scale_y', 0.30)
        self.declare_parameter('joy_scale_z', 0.30)
        self.declare_parameter('joy_invert_x', False)
        self.declare_parameter('joy_invert_y', False)
        self.declare_parameter('joy_invert_z', False)
        self.declare_parameter('min_input_magnitude', 0.05)

        self.speed_scale = self.get_parameter('speed_scale').value
        self.max_linear = self.get_parameter('max_linear_vel').value
        self.max_angular = self.get_parameter('max_angular_vel').value
        self.no_input_timeout = self.get_parameter('no_input_timeout').value
        self.min_input_mag = self.get_parameter('min_input_magnitude').value

        self.joy_axes = [
            self.get_parameter('joy_axis_x').value,
            self.get_parameter('joy_axis_y').value,
            self.get_parameter('joy_axis_z').value,
        ]
        self.joy_scales = [
            self.get_parameter('joy_scale_x').value,
            self.get_parameter('joy_scale_y').value,
            self.get_parameter('joy_scale_z').value,
        ]
        self.joy_invert = [
            self.get_parameter('joy_invert_x').value,
            self.get_parameter('joy_invert_y').value,
            self.get_parameter('joy_invert_z').value,
        ]

        # State
        self.latest_scores = None
        self.human_velocity = np.zeros(3)
        self.human_input_active = False
        self.last_joy_time = self.get_clock().now()
        self.cumulative_input = 0.0  # For experiment logging
        self.current_state = 'IDLE'

        # Subscribers
        self.intent_sub = self.create_subscription(
            IntentScoreArray, '/vosa/intent_scores',
            self.intent_callback, 10)

        self.joy_sub = self.create_subscription(
            Joy, '/joy', self.joy_callback, 10)

        # Publishers
        self.cmd_pub = self.create_publisher(
            Twist, '/vosa/cmd_vel', 10)

        self.state_pub = self.create_publisher(
            ArbitrationState, '/vosa/arbitration_state', 10)

        self.alpha_pub = self.create_publisher(
            Float32, '/vosa/alpha', 10)

        # Control loop timer
        rate = self.get_parameter('control_rate').value
        self.timer = self.create_timer(1.0 / rate, self.control_tick)

        self.get_logger().info(
            f'VOSA Arbitration initialized — '
            f'speed_scale={self.speed_scale}, '
            f'max_vel=({self.max_linear}, {self.max_angular}), '
            f'rate={rate}Hz')

    def joy_callback(self, msg: Joy):
        """Extract velocity from joystick."""
        if len(msg.axes) < max(self.joy_axes) + 1:
            return

        raw = np.array([
            msg.axes[self.joy_axes[0]] * (-1.0 if self.joy_invert[0] else 1.0),
            msg.axes[self.joy_axes[1]] * (-1.0 if self.joy_invert[1] else 1.0),
            msg.axes[self.joy_axes[2]] * (-1.0 if self.joy_invert[2] else 1.0),
        ])

        magnitude = np.linalg.norm(raw)
        if magnitude > self.min_input_mag:
            # Normalize then use as direction (like VOSA)
            self.human_velocity = raw / magnitude
            self.human_input_active = True
        else:
            self.human_velocity = np.zeros(3)
            self.human_input_active = False

        self.last_joy_time = self.get_clock().now()
        self.cumulative_input += compute_input_magnitude(raw)

    def intent_callback(self, msg: IntentScoreArray):
        """Store latest intent scores."""
        self.latest_scores = msg

    def control_tick(self):
        """Main control loop — compute blended command and publish."""
        now = self.get_clock().now()

        # Watchdog: check for joystick timeout
        joy_age = (now - self.last_joy_time).nanoseconds / 1e9
        if joy_age > self.no_input_timeout:
            self.human_velocity = np.zeros(3)
            self.human_input_active = False

        # Default: pure human teleoperation
        alpha = 0.0
        robot_dir = np.zeros(3)
        target_id = ''
        target_dist = 0.0

        # Get inferred target direction and alpha from intent scores
        if self.latest_scores is not None and self.latest_scores.inferred_index >= 0:
            idx = self.latest_scores.inferred_index
            if idx < len(self.latest_scores.scores):
                score = self.latest_scores.scores[idx]
                alpha = score.alpha
                robot_dir = np.array([
                    score.direction.x,
                    score.direction.y,
                    score.direction.z])
                target_id = score.object_id
                target_dist = score.distance

        # Compute blended velocity
        blended, actual_alpha = blend_inputs(
            self.human_velocity, robot_dir, alpha,
            speed_scale=self.speed_scale,
            max_linear=self.max_linear,
            max_angular=self.max_angular)

        # Publish velocity command
        cmd = Twist()
        cmd.linear.x = float(blended[0])
        cmd.linear.y = float(blended[1])
        cmd.linear.z = float(blended[2])
        cmd.angular.x = float(blended[3])
        cmd.angular.y = float(blended[4])
        cmd.angular.z = float(blended[5])
        self.cmd_pub.publish(cmd)

        # Publish alpha
        alpha_msg = Float32(data=actual_alpha)
        self.alpha_pub.publish(alpha_msg)

        # Publish full arbitration state
        state = ArbitrationState()
        state.header.stamp = now.to_msg()
        state.state = self.current_state
        state.previous_state = self.current_state
        state.alpha = actual_alpha
        state.alpha_raw = alpha
        state.alpha_method = 'piecewise'
        state.target_id = target_id
        state.target_direction = Vector3(
            x=float(robot_dir[0]),
            y=float(robot_dir[1]),
            z=float(robot_dir[2]))
        state.target_distance = target_dist
        state.human_direction = Vector3(
            x=float(self.human_velocity[0]),
            y=float(self.human_velocity[1]),
            z=float(self.human_velocity[2]))
        state.human_input_magnitude = float(np.linalg.norm(self.human_velocity))
        state.human_input_active = self.human_input_active
        state.blended_cmd = cmd
        self.state_pub.publish(state)


def main(args=None):
    rclpy.init(args=args)
    node = ArbitrationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
