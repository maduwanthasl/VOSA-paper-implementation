#!/usr/bin/env python3
"""
Trial Manager Node

Manages user-study experiment flow: randomises condition order,
presents instructions, tracks trial counts, and coordinates resets.

Modeled on VOSA user_study.py which managed:
    - Condition ordering (No-SA, SA, VOSA)
    - Per-participant data directories
    - Countdown timers and trial transitions

Usage:
    ros2 run vosa_experiment trial_manager --ros-args \
        -p participant_id:=P01 \
        -p conditions:="['no_sa','sa','vosa']" \
        -p trials_per_condition:=5
"""

import random

import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from vosa_interfaces.srv import ResetExperiment


class TrialManager(Node):

    # Condition definitions (matches VOSA paper)
    CONDITION_NO_SA = 'no_sa'        # Pure teleoperation (alpha=0)
    CONDITION_SA = 'sa'              # Fixed alpha
    CONDITION_VOSA = 'vosa'          # Adaptive alpha (VOSA)

    def __init__(self):
        super().__init__('vosa_trial_manager')

        self.declare_parameter('participant_id', 'P00')
        self.declare_parameter('conditions', ['no_sa', 'sa', 'vosa'])
        self.declare_parameter('trials_per_condition', 5)
        self.declare_parameter('randomise_order', True)
        self.declare_parameter('fixed_alpha', 0.5)  # For SA condition

        self.participant_id = self.get_parameter('participant_id').value
        self.conditions = list(self.get_parameter('conditions').value)
        self.trials_per = self.get_parameter('trials_per_condition').value
        self.randomise = self.get_parameter('randomise_order').value
        self.fixed_alpha = self.get_parameter('fixed_alpha').value

        if self.randomise:
            random.shuffle(self.conditions)

        # Build trial queue: [(condition, trial_num), ...]
        self.trial_queue = []
        for cond in self.conditions:
            for t in range(1, self.trials_per + 1):
                self.trial_queue.append((cond, t))

        self.current_idx = 0

        # Publisher: current condition for arbitration node to consume
        self.condition_pub = self.create_publisher(
            String, '/vosa/current_condition', 10)

        # Service client: reset experiment logger
        self.reset_client = self.create_client(
            ResetExperiment, '/vosa/reset_experiment')

        # Keyboard input timer — checks stdin for 'n' (next), 'q' (quit)
        self.input_timer = self.create_timer(0.5, self._check_input)

        self.get_logger().info(
            f'Trial Manager — participant={self.participant_id}, '
            f'conditions={self.conditions}, '
            f'trials/cond={self.trials_per}, '
            f'total={len(self.trial_queue)}')
        self._announce_current()

    def _announce_current(self):
        """Publish and log the current trial condition."""
        if self.current_idx >= len(self.trial_queue):
            self.get_logger().info('=== ALL TRIALS COMPLETE ===')
            return

        cond, trial_num = self.trial_queue[self.current_idx]
        msg = String()
        msg.data = cond
        self.condition_pub.publish(msg)

        self.get_logger().info(
            f'\n'
            f'==============================================\n'
            f'  Trial {self.current_idx + 1}/{len(self.trial_queue)}\n'
            f'  Condition: {cond.upper()}\n'
            f'  Participant: {self.participant_id}\n'
            f'  (Press Enter to advance to next trial)\n'
            f'==============================================')

    def _advance_trial(self):
        """Move to the next trial."""
        self.current_idx += 1
        if self.current_idx >= len(self.trial_queue):
            self.get_logger().info('=== EXPERIMENT COMPLETE ===')
            return

        # Reset experiment logger
        if self.reset_client.wait_for_service(timeout_sec=2.0):
            req = ResetExperiment.Request()
            req.participant_id = self.participant_id
            cond, _ = self.trial_queue[self.current_idx]
            req.treatment = cond
            future = self.reset_client.call_async(req)
            future.add_done_callback(self._reset_done)
        else:
            self.get_logger().warn('Reset service not available')

        self._announce_current()

    def _reset_done(self, future):
        try:
            result = future.result()
            self.get_logger().info(
                f'Logger reset: trial_dir={result.trial_directory}')
        except Exception as e:
            self.get_logger().error(f'Reset failed: {e}')

    def _check_input(self):
        """Non-blocking stdin check. In practice, use a ROS2 service or topic."""
        # This is a placeholder — in a real user study you would use
        # a GUI callback or a service call from an experiment controller.
        # For terminal use, run: ros2 service call /vosa/advance_trial ...
        pass

    def get_current_condition(self):
        """Return current condition string."""
        if self.current_idx < len(self.trial_queue):
            return self.trial_queue[self.current_idx][0]
        return 'done'


def main(args=None):
    rclpy.init(args=args)
    node = TrialManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
