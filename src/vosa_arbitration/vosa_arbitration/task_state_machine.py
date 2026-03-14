#!/usr/bin/env python3
"""
VOSA Task State Machine

Implements the sense → approach → grasp → transport → place cycle
from the VOSA pick_and_place_vision.py main loop.

States:
    IDLE        — Waiting for objects and human input
    SENSING     — Observing objects, building candidate list
    APPROACHING — Moving toward inferred target with shared control
    GRASPING    — Closing gripper on target
    TRANSPORTING — Moving grasped object toward place location
    PLACING     — Opening gripper at place location
    DONE        — Task complete

Transitions are driven by:
    - Object detection (candidates available)
    - Distance thresholds (near target)
    - Gripper state
    - Joystick buttons
"""

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from std_msgs.msg import Float64, String, Bool
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy

from vosa_interfaces.msg import (
    IntentScoreArray, ObjectCandidateArray,
    ArbitrationState, ExperimentEvent)


class TaskState:
    IDLE = 'IDLE'
    SENSING = 'SENSING'
    APPROACHING = 'APPROACHING'
    GRASPING = 'GRASPING'
    TRANSPORTING = 'TRANSPORTING'
    PLACING = 'PLACING'
    DONE = 'DONE'


class TaskStateMachine(Node):
    """
    Manages the high-level task flow for VOSA pick-and-place experiments.
    """

    def __init__(self):
        super().__init__('vosa_state_machine')

        # Parameters
        self.declare_parameter('grasp_distance_threshold', 0.05)  # meters
        self.declare_parameter('place_distance_threshold', 0.05)
        self.declare_parameter('gripper_close_value', 0.65)  # 0-1 gripper position
        self.declare_parameter('gripper_open_value', 0.0)
        self.declare_parameter('grasp_button', 2)      # Joystick button index for close
        self.declare_parameter('release_button', 5)     # Joystick button index for open
        self.declare_parameter('reset_button', 3)       # Y button equivalent
        self.declare_parameter('state_rate', 10.0)      # Hz
        # Place locations (configurable)
        self.declare_parameter('place_x', 0.3)
        self.declare_parameter('place_y', 0.0)
        self.declare_parameter('place_z', 0.15)

        self.grasp_thresh = self.get_parameter('grasp_distance_threshold').value
        self.place_thresh = self.get_parameter('place_distance_threshold').value
        self.gripper_close = self.get_parameter('gripper_close_value').value
        self.gripper_open = self.get_parameter('gripper_open_value').value

        self.grasp_btn = self.get_parameter('grasp_button').value
        self.release_btn = self.get_parameter('release_button').value
        self.reset_btn = self.get_parameter('reset_button').value

        # State
        self.state = TaskState.IDLE
        self.previous_state = TaskState.IDLE
        self.gripper_closed = False
        self.target_distance = float('inf')
        self.has_candidates = False

        # Subscribers
        self.intent_sub = self.create_subscription(
            IntentScoreArray, '/vosa/intent_scores',
            self.intent_callback, 10)

        self.candidates_sub = self.create_subscription(
            ObjectCandidateArray, '/vosa/object_candidates',
            self.candidates_callback, 10)

        self.joy_sub = self.create_subscription(
            Joy, '/joy', self.joy_callback, 10)

        # Publishers
        self.gripper_pub = self.create_publisher(
            Float64, '/vosa/gripper_cmd', 10)

        self.state_pub = self.create_publisher(
            String, '/vosa/task_state', 10)

        self.event_pub = self.create_publisher(
            ExperimentEvent, '/vosa/experiment_events', 10)

        # State machine timer
        rate = self.get_parameter('state_rate').value
        self.timer = self.create_timer(1.0 / rate, self.state_tick)

        self.get_logger().info(
            f'VOSA State Machine initialized — '
            f'grasp_thresh={self.grasp_thresh}m, '
            f'place_thresh={self.place_thresh}m')

    def intent_callback(self, msg: IntentScoreArray):
        """Update target distance from latest scores."""
        if msg.inferred_index >= 0 and msg.inferred_index < len(msg.scores):
            self.target_distance = msg.scores[msg.inferred_index].distance

    def candidates_callback(self, msg: ObjectCandidateArray):
        """Track whether we have any candidates."""
        self.has_candidates = len(msg.candidates) > 0

    def joy_callback(self, msg: Joy):
        """Handle gripper and reset buttons.

        Reference: VOSA controller_callback() gripper triggers
        """
        if len(msg.buttons) <= max(self.grasp_btn, self.release_btn, self.reset_btn):
            # Also check axes for trigger-based gripper (RadioMaster)
            return

        # Gripper close (e.g., left trigger)
        if len(msg.axes) > self.grasp_btn and msg.axes[self.grasp_btn] == -1.0:
            if not self.gripper_closed:
                self._close_gripper()

        # Gripper open (e.g., right trigger)
        if len(msg.axes) > self.release_btn and msg.axes[self.release_btn] == -1.0:
            if self.gripper_closed:
                self._open_gripper()

        # Reset button
        if len(msg.buttons) > self.reset_btn and msg.buttons[self.reset_btn] == 1:
            self._transition_to(TaskState.IDLE)
            self.get_logger().info('Reset requested — returning to IDLE')

    def _close_gripper(self):
        """Send gripper close command."""
        msg = Float64()
        msg.data = self.gripper_close
        self.gripper_pub.publish(msg)
        self.gripper_closed = True
        self._publish_event('GRASP', f'Gripper closed at value={self.gripper_close}')
        self.get_logger().info('Gripper CLOSED')

    def _open_gripper(self):
        """Send gripper open command."""
        msg = Float64()
        msg.data = self.gripper_open
        self.gripper_pub.publish(msg)
        self.gripper_closed = False
        self._publish_event('PLACE', f'Gripper opened at value={self.gripper_open}')
        self.get_logger().info('Gripper OPENED')

    def _transition_to(self, new_state: str):
        """Transition to a new state with event logging."""
        if new_state != self.state:
            self.previous_state = self.state
            self.get_logger().info(f'State: {self.state} → {new_state}')
            self._publish_event('STATE_CHANGE',
                                f'{self.state} -> {new_state}')
            self.state = new_state
            self._publish_state()

    def state_tick(self):
        """Main state machine update loop.

        Reference: VOSA main loop state transitions based on gripper and objects.
        """
        if self.state == TaskState.IDLE:
            if self.has_candidates:
                self._transition_to(TaskState.SENSING)

        elif self.state == TaskState.SENSING:
            if self.has_candidates:
                self._transition_to(TaskState.APPROACHING)
            elif not self.has_candidates:
                self._transition_to(TaskState.IDLE)

        elif self.state == TaskState.APPROACHING:
            if self.gripper_closed:
                self._transition_to(TaskState.TRANSPORTING)
            elif not self.has_candidates:
                self._transition_to(TaskState.SENSING)

        elif self.state == TaskState.TRANSPORTING:
            if not self.gripper_closed:
                self._transition_to(TaskState.PLACING)

        elif self.state == TaskState.PLACING:
            self._transition_to(TaskState.DONE)

        elif self.state == TaskState.DONE:
            # Stay in DONE until reset
            pass

        self._publish_state()

    def _publish_state(self):
        """Publish current state for monitoring."""
        msg = String()
        msg.data = self.state
        self.state_pub.publish(msg)

    def _publish_event(self, event_type: str, details: str = ''):
        """Publish experiment event."""
        event = ExperimentEvent()
        event.header.stamp = self.get_clock().now().to_msg()
        event.event_type = event_type
        event.details = details
        self.event_pub.publish(event)


def main(args=None):
    rclpy.init(args=args)
    node = TaskStateMachine()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
