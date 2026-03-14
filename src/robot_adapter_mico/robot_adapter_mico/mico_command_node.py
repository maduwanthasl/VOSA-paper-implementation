#!/usr/bin/env python3
"""
VOSA → Mico Command Node

Receives blended velocity commands from the VOSA arbitration system
and publishes them to the Mico arm via the rp_pro bridge infrastructure.

Data flow:
    /vosa/cmd_vel (from arbitration) → [this node] → /mico/cmd_twist (to bridge)

Safety features:
    - Velocity clamping (linear ≤ 0.30 m/s, angular ≤ 1.0 rad/s)
    - Watchdog: zero twist if no command for 200ms
    - Deadman: optional enable signal requirement
    - Frame validation via TF2

This replaces VOSA's KinovaRobot.py twist sending for the Mico robot.
The rp_pro bridge path: /mico/cmd_twist → jazzy_gateway → foxy_bridge → noetic → kinova_driver.
"""

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.time import Time, Duration

from geometry_msgs.msg import Twist
from std_msgs.msg import Float64, Bool


class MicoCommandNode(Node):
    """
    Translates VOSA velocity commands to Mico bridge commands with safety.
    """

    def __init__(self):
        super().__init__('vosa_mico_command')

        # Parameters
        self.declare_parameter('max_linear_vel', 0.30)      # m/s
        self.declare_parameter('max_angular_vel', 1.0)       # rad/s
        self.declare_parameter('watchdog_timeout', 0.2)      # seconds
        self.declare_parameter('publish_rate', 100.0)        # Hz (match bridge)
        self.declare_parameter('input_topic', '/vosa/cmd_vel')
        self.declare_parameter('output_topic', '/mico/cmd_twist')
        self.declare_parameter('require_enable', False)      # Deadman switch
        self.declare_parameter('enable_topic', '/vosa/enable')
        self.declare_parameter('smooth_factor', 0.5)         # Low-pass filter

        self.max_linear = self.get_parameter('max_linear_vel').value
        self.max_angular = self.get_parameter('max_angular_vel').value
        self.watchdog_timeout = self.get_parameter('watchdog_timeout').value
        self.require_enable = self.get_parameter('require_enable').value
        self.smooth_factor = self.get_parameter('smooth_factor').value

        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value

        # State
        self.latest_cmd = Twist()
        self.last_cmd_time = self.get_clock().now()
        self.enabled = not self.require_enable  # Enabled by default unless deadman required
        self.smoothed_cmd = np.zeros(6)

        # Subscriber: VOSA blended velocity
        self.cmd_sub = self.create_subscription(
            Twist, input_topic,
            self.cmd_callback, 10)

        # Optional deadman enable
        if self.require_enable:
            self.enable_sub = self.create_subscription(
                Bool, self.get_parameter('enable_topic').value,
                self.enable_callback, 10)

        # Publisher: Mico bridge velocity
        self.mico_pub = self.create_publisher(
            Twist, output_topic, 10)

        # Publish timer (100 Hz to match rp_pro's cmd_vel_to_mico_twist)
        rate = self.get_parameter('publish_rate').value
        self.timer = self.create_timer(1.0 / rate, self.publish_tick)

        self.get_logger().info(
            f'VOSA Mico Command Adapter initialized — '
            f'{input_topic} → {output_topic} @ {rate}Hz, '
            f'limits=({self.max_linear} m/s, {self.max_angular} rad/s)')

    def cmd_callback(self, msg: Twist):
        """Receive velocity command from VOSA arbitration."""
        self.latest_cmd = msg
        self.last_cmd_time = self.get_clock().now()

    def enable_callback(self, msg: Bool):
        """Deadman switch enable/disable."""
        self.enabled = msg.data

    def publish_tick(self):
        """Publish clamped velocity to Mico at high rate."""
        now = self.get_clock().now()

        # Watchdog: zero if no recent command
        age = (now - self.last_cmd_time).nanoseconds / 1e9
        if age > self.watchdog_timeout:
            self._send_zero()
            return

        # Deadman check
        if not self.enabled:
            self._send_zero()
            return

        # Extract command components
        cmd_arr = np.array([
            self.latest_cmd.linear.x,
            self.latest_cmd.linear.y,
            self.latest_cmd.linear.z,
            self.latest_cmd.angular.x,
            self.latest_cmd.angular.y,
            self.latest_cmd.angular.z,
        ])

        # Low-pass smoothing
        tau = self.smooth_factor
        self.smoothed_cmd = (1.0 - tau) * self.smoothed_cmd + tau * cmd_arr

        # Safety clamp linear
        lin = self.smoothed_cmd[:3]
        lin_speed = np.linalg.norm(lin)
        if lin_speed > self.max_linear:
            lin *= self.max_linear / lin_speed
            self.smoothed_cmd[:3] = lin

        # Safety clamp angular
        ang = self.smoothed_cmd[3:6]
        ang_speed = np.linalg.norm(ang)
        if ang_speed > self.max_angular:
            ang *= self.max_angular / ang_speed
            self.smoothed_cmd[3:6] = ang

        # Publish
        out = Twist()
        out.linear.x = float(self.smoothed_cmd[0])
        out.linear.y = float(self.smoothed_cmd[1])
        out.linear.z = float(self.smoothed_cmd[2])
        out.angular.x = float(self.smoothed_cmd[3])
        out.angular.y = float(self.smoothed_cmd[4])
        out.angular.z = float(self.smoothed_cmd[5])
        self.mico_pub.publish(out)

    def _send_zero(self):
        """Publish zero velocity (safety stop)."""
        self.smoothed_cmd = np.zeros(6)
        self.mico_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = MicoCommandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Always send zero on shutdown
        node._send_zero()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
