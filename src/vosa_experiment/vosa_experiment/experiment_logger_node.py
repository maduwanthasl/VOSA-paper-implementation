#!/usr/bin/env python3
"""
VOSA Experiment Logger Node

Subscribes to experiment events and system state, logs everything to
per-trial CSV and JSON files. Mirrors the VOSA user_study.py logging pattern.

Recorded fields per timestep:
    - timestamp, trial_id, condition
    - alpha, confidence, top_goal_id
    - ee_position (x, y, z)
    - joy_input (axes)
    - robot_velocity (twist)
    - task_state, event_type

Output directory structure:
    ~/vosa_logs/
        experiment_YYYYMMDD_HHMMSS/
            trial_001_shared.csv
            trial_002_teleop.csv
            meta.json
"""

import csv
import json
import os
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float32, String
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from vosa_interfaces.msg import (
    ArbitrationState,
    ExperimentEvent,
    IntentScoreArray,
)
from vosa_interfaces.srv import ResetExperiment


class ExperimentLoggerNode(Node):

    def __init__(self):
        super().__init__('vosa_experiment_logger')

        # Parameters
        self.declare_parameter('log_dir', '~/vosa_logs')
        self.declare_parameter('participant_id', 'P00')
        self.declare_parameter('condition', 'shared')  # 'shared' | 'teleop' | 'auto'
        self.declare_parameter('log_rate', 30.0)        # Hz

        log_root = self.get_parameter('log_dir').value
        self.participant = self.get_parameter('participant_id').value
        self.condition = self.get_parameter('condition').value

        # Create session directory
        ts = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.session_dir = Path(os.path.expanduser(log_root)) / f'experiment_{ts}'
        self.session_dir.mkdir(parents=True, exist_ok=True)

        # State accumulators
        self.trial_id = 0
        self.csv_file = None
        self.csv_writer = None
        self.trial_events = []
        self.trial_start_time = None

        # Latest state cache
        self.latest_alpha = 0.0
        self.latest_scores = []
        self.latest_joy_axes = []
        self.latest_cmd_vel = Twist()
        self.latest_task_state = 'IDLE'
        self.latest_arb_state = None

        # Subscribers
        self.create_subscription(
            Float32, '/vosa/alpha',
            self._alpha_cb, 10)
        self.create_subscription(
            IntentScoreArray, '/vosa/intent_scores',
            self._scores_cb, 10)
        self.create_subscription(
            Joy, '/joy',
            self._joy_cb, 10)
        self.create_subscription(
            Twist, '/vosa/cmd_vel',
            self._cmd_vel_cb, 10)
        self.create_subscription(
            String, '/vosa/task_state',
            self._task_state_cb, 10)
        self.create_subscription(
            ArbitrationState, '/vosa/arbitration_state',
            self._arb_state_cb, 10)
        self.create_subscription(
            ExperimentEvent, '/vosa/experiment_events',
            self._event_cb, 10)

        # Reset service
        self.reset_srv = self.create_service(
            ResetExperiment, '/vosa/reset_experiment',
            self._reset_cb)

        # Periodic logging timer
        rate = self.get_parameter('log_rate').value
        self.log_timer = self.create_timer(1.0 / rate, self._log_tick)

        # Write session metadata
        self._write_meta()

        self.get_logger().info(
            f'Experiment Logger initialized — '
            f'participant={self.participant}, condition={self.condition}, '
            f'dir={self.session_dir}')

    # ───────── Subscriber callbacks ─────────

    def _alpha_cb(self, msg):
        self.latest_alpha = msg.data

    def _scores_cb(self, msg):
        self.latest_scores = [
            {'label': s.object_id, 'confidence': s.raw_confidence, 'probability': s.smoothed_confidence}
            for s in msg.scores
        ]

    def _joy_cb(self, msg):
        self.latest_joy_axes = list(msg.axes)

    def _cmd_vel_cb(self, msg):
        self.latest_cmd_vel = msg

    def _task_state_cb(self, msg):
        self.latest_task_state = msg.data

    def _arb_state_cb(self, msg):
        self.latest_arb_state = msg

    def _event_cb(self, msg: ExperimentEvent):
        """Log experiment events (trial start/end, errors)."""
        stamp = msg.header.stamp
        event = {
            'timestamp': f'{stamp.sec}.{stamp.nanosec:09d}',
            'event_type': msg.event_type,
            'trial_number': msg.trial_number,
            'details': msg.details,
        }
        self.trial_events.append(event)
        self.get_logger().info(
            f'Event: {msg.event_type} trial={msg.trial_number} — {msg.details}')

        # Auto-manage trial CSV files
        if msg.event_type == 'TRIAL_START':
            self._start_trial(msg.trial_number)
        elif msg.event_type == 'TRIAL_END':
            self._end_trial()

    # ───────── Trial management ─────────

    def _start_trial(self, trial_id: int):
        """Open a new CSV file for this trial."""
        self._end_trial()  # Close any open trial

        self.trial_id = trial_id
        self.trial_start_time = self.get_clock().now()

        filename = f'trial_{trial_id:03d}_{self.condition}.csv'
        filepath = self.session_dir / filename

        self.csv_file = open(filepath, 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)

        # Header
        self.csv_writer.writerow([
            'timestamp_s', 'trial_id', 'condition', 'task_state',
            'alpha',
            'top_label', 'top_confidence', 'top_probability',
            'ee_cmd_lx', 'ee_cmd_ly', 'ee_cmd_lz',
            'ee_cmd_ax', 'ee_cmd_ay', 'ee_cmd_az',
            'joy_ax0', 'joy_ax1', 'joy_ax2',
            'joy_ax3', 'joy_ax4', 'joy_ax5',
        ])

        self.get_logger().info(f'Trial {trial_id} started → {filepath}')

    def _end_trial(self):
        """Close the current trial CSV."""
        if self.csv_file is not None:
            duration = 0.0
            if self.trial_start_time is not None:
                duration = (self.get_clock().now() - self.trial_start_time).nanoseconds / 1e9
            self.get_logger().info(
                f'Trial {self.trial_id} ended — duration={duration:.1f}s')
            self.csv_file.close()
            self.csv_file = None
            self.csv_writer = None

    # ───────── Periodic logging ─────────

    def _log_tick(self):
        """Write one row to current trial CSV."""
        if self.csv_writer is None:
            return

        now_s = self.get_clock().now().nanoseconds / 1e9

        # Top scoring goal
        top_label = ''
        top_conf = 0.0
        top_prob = 0.0
        if self.latest_scores:
            top = max(self.latest_scores, key=lambda s: s['confidence'])
            top_label = top['label']
            top_conf = top['confidence']
            top_prob = top['probability']

        # Joy axes (pad to 6)
        joy = self.latest_joy_axes + [0.0] * (6 - len(self.latest_joy_axes))

        v = self.latest_cmd_vel
        self.csv_writer.writerow([
            f'{now_s:.4f}', self.trial_id, self.condition, self.latest_task_state,
            f'{self.latest_alpha:.4f}',
            top_label, f'{top_conf:.4f}', f'{top_prob:.4f}',
            f'{v.linear.x:.4f}', f'{v.linear.y:.4f}', f'{v.linear.z:.4f}',
            f'{v.angular.x:.4f}', f'{v.angular.y:.4f}', f'{v.angular.z:.4f}',
            f'{joy[0]:.4f}', f'{joy[1]:.4f}', f'{joy[2]:.4f}',
            f'{joy[3]:.4f}', f'{joy[4]:.4f}', f'{joy[5]:.4f}',
        ])

    # ───────── Service ─────────

    def _reset_cb(self, request, response):
        """Handle reset experiment service call."""
        self._end_trial()
        self.trial_events = []

        # Update condition if provided
        if request.treatment:
            self.condition = request.treatment

        response.success = True
        response.trial_directory = str(self.session_dir)
        response.trial_number = self.trial_id
        response.message = f'Reset OK, condition={self.condition}'
        self.get_logger().info(
            f'Experiment reset — condition={self.condition}')
        return response

    # ───────── Metadata ─────────

    def _write_meta(self):
        """Write session metadata JSON."""
        meta = {
            'participant_id': self.participant,
            'condition': self.condition,
            'session_dir': str(self.session_dir),
            'start_time': datetime.now().isoformat(),
            'ros2_distro': 'jazzy',
            'robot': 'kinova_mico_m1n6s200',
            'vosa_version': '0.1.0',
        }
        meta_path = self.session_dir / 'meta.json'
        with open(meta_path, 'w') as f:
            json.dump(meta, f, indent=2)

    def destroy_node(self):
        self._end_trial()
        # Write final events log
        events_path = self.session_dir / 'events.json'
        with open(events_path, 'w') as f:
            json.dump(self.trial_events, f, indent=2)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ExperimentLoggerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
