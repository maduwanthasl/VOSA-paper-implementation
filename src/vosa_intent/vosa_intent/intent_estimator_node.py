#!/usr/bin/env python3
"""
VOSA Intent Estimator Node

Core VOSA node that computes per-object intent scores using:
1. Joystick directional agreement (cosine similarity between human input and EE→object direction)
2. Distance proximity (exponential decay)
3. Softmax goal inference
4. Alpha mapping (linear/sigmoid/piecewise)

This is the ROS 2 port of the scoring logic from:
  VOSA/hri-kinova-research/src/shared_control/real/pick_and_place_vision.py

Input topics:
    /vosa/object_candidates (ObjectCandidateArray) — from vosa_perception
    /joy (sensor_msgs/Joy) — raw joystick input

TF2 lookups:
    base_frame → ee_frame — to get current EE position

Output topics:
    /vosa/intent_scores (IntentScoreArray) — per-object scores + inferred target
    /vosa/intent_markers (MarkerArray) — visualization
"""

import math
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from sensor_msgs.msg import Joy
from geometry_msgs.msg import Vector3, Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA, Float32

import tf2_ros

from vosa_interfaces.msg import (
    ObjectCandidateArray, IntentScore, IntentScoreArray)
from vosa_intent.scoring import (
    compute_direction_to_goal, compute_confidence, compute_alpha,
    infer_goal, ema_smooth, cosine_similarity_2d)


class IntentEstimatorNode(Node):
    """
    Estimates user intent by scoring each object candidate based on
    joystick direction agreement and proximity.
    """

    def __init__(self):
        super().__init__('vosa_intent_estimator')

        # --- Parameters ---
        self.declare_parameter('base_frame', 'root')
        self.declare_parameter('ee_frame', 'm1n6s200_end_effector')
        self.declare_parameter('w1', 0.3)               # Directional agreement weight
        self.declare_parameter('w2', 0.7)               # Distance proximity weight
        self.declare_parameter('alpha_method', 'piecewise')
        self.declare_parameter('alpha_min', 0.0)
        self.declare_parameter('alpha_max', 0.8)
        self.declare_parameter('ema_tau', 0.3)           # Smoothing factor
        self.declare_parameter('min_input_magnitude', 0.05)  # Dead zone
        self.declare_parameter('scoring_rate', 20.0)     # Hz
        # Joystick axis mapping (RadioMaster Pocket defaults)
        self.declare_parameter('joy_axis_x', 0)
        self.declare_parameter('joy_axis_y', 1)
        self.declare_parameter('joy_axis_z', 2)
        self.declare_parameter('joy_invert_x', False)
        self.declare_parameter('joy_invert_y', False)
        self.declare_parameter('joy_invert_z', False)

        self.base_frame = self.get_parameter('base_frame').value
        self.ee_frame = self.get_parameter('ee_frame').value
        self.w1 = self.get_parameter('w1').value
        self.w2 = self.get_parameter('w2').value
        self.alpha_method = self.get_parameter('alpha_method').value
        self.alpha_min = self.get_parameter('alpha_min').value
        self.alpha_max = self.get_parameter('alpha_max').value
        self.ema_tau = self.get_parameter('ema_tau').value
        self.min_input_mag = self.get_parameter('min_input_magnitude').value

        self.joy_axes = [
            self.get_parameter('joy_axis_x').value,
            self.get_parameter('joy_axis_y').value,
            self.get_parameter('joy_axis_z').value,
        ]
        self.joy_invert = [
            self.get_parameter('joy_invert_x').value,
            self.get_parameter('joy_invert_y').value,
            self.get_parameter('joy_invert_z').value,
        ]

        # --- State ---
        self.latest_candidates = None
        self.human_direction = np.zeros(3)
        self.last_nonzero_direction = np.zeros(3)
        self.human_input_active = False
        self.ee_position = np.zeros(3)
        self.smoothed_alphas = {}  # object_id → smoothed alpha

        # --- TF2 ---
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # --- Subscribers ---
        self.candidate_sub = self.create_subscription(
            ObjectCandidateArray, '/vosa/object_candidates',
            self.candidate_callback, 10)

        self.joy_sub = self.create_subscription(
            Joy, '/joy', self.joy_callback, 10)

        # --- Publishers ---
        self.intent_pub = self.create_publisher(
            IntentScoreArray, '/vosa/intent_scores', 10)

        self.alpha_pub = self.create_publisher(
            Float32, '/vosa/alpha', 10)

        self.target_id_pub = self.create_publisher(
            rclpy.publisher.Publisher,  # We'll use std_msgs/String
            '/vosa/target_id', 10) if False else None  # Placeholder

        self.marker_pub = self.create_publisher(
            MarkerArray, '/vosa/intent_markers', 10)

        # --- Timer ---
        rate = self.get_parameter('scoring_rate').value
        self.timer = self.create_timer(1.0 / rate, self.scoring_tick)

        self.get_logger().info(
            f'VOSA Intent Estimator initialized — '
            f'w1={self.w1}, w2={self.w2}, method={self.alpha_method}, '
            f'alpha_range=[{self.alpha_min}, {self.alpha_max}], '
            f'ee_frame={self.ee_frame}, base_frame={self.base_frame}')

    def joy_callback(self, msg: Joy):
        """Extract normalized joystick direction from raw Joy message.

        Reference: VOSA controller_callback() — uses axes [1, 0, 4] for Xbox.
        We use configurable axis mapping.
        """
        if len(msg.axes) < max(self.joy_axes) + 1:
            return

        raw = np.array([
            msg.axes[self.joy_axes[0]] * (-1.0 if self.joy_invert[0] else 1.0),
            msg.axes[self.joy_axes[1]] * (-1.0 if self.joy_invert[1] else 1.0),
            msg.axes[self.joy_axes[2]] * (-1.0 if self.joy_invert[2] else 1.0),
        ])

        magnitude = np.linalg.norm(raw)
        if magnitude > self.min_input_mag:
            self.human_direction = raw / magnitude  # Normalize like VOSA
            self.last_nonzero_direction = self.human_direction.copy()
            self.human_input_active = True
        else:
            self.human_direction = np.zeros(3)
            self.human_input_active = False

    def candidate_callback(self, msg: ObjectCandidateArray):
        """Store latest object candidates."""
        self.latest_candidates = msg

    def _update_ee_position(self) -> bool:
        """Lookup current EE position via TF2."""
        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame, self.ee_frame,
                Time(), timeout=rclpy.duration.Duration(seconds=0.1))
            t = transform.transform.translation
            self.ee_position = np.array([t.x, t.y, t.z])
            return True
        except (tf2_ros.LookupException,
                tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as e:
            self.get_logger().debug(f'TF lookup failed: {e}', throttle_duration_sec=5.0)
            return False

    def scoring_tick(self):
        """Main scoring loop — runs at scoring_rate Hz."""
        if self.latest_candidates is None:
            return

        if not self._update_ee_position():
            return

        candidates = self.latest_candidates.candidates
        if not candidates:
            # Publish empty scores
            empty = IntentScoreArray()
            empty.header = self.latest_candidates.header
            empty.inferred_target_id = ''
            empty.inferred_confidence = 0.0
            empty.inferred_index = -1
            self.intent_pub.publish(empty)
            return

        # Use last nonzero direction for scoring (like VOSA's last_nonzero_uh)
        human_inp = self.last_nonzero_direction if np.linalg.norm(
            self.last_nonzero_direction) > 1e-9 else np.zeros(3)

        # Compute per-object scores
        scores = IntentScoreArray()
        scores.header = self.latest_candidates.header
        raw_confidences = []

        for cand in candidates:
            goal_pos = np.array([
                cand.position.x, cand.position.y, cand.position.z])

            direction = compute_direction_to_goal(self.ee_position, goal_pos)
            dist = np.linalg.norm(goal_pos - self.ee_position)

            # VOSA confidence formula
            raw_conf = compute_confidence(
                human_inp, direction, dist, self.w1, self.w2)
            raw_confidences.append(raw_conf)

            # Cosine similarity (for diagnostics)
            cos_sim = cosine_similarity_2d(human_inp, direction)

            # EMA smoothing for alpha
            prev_alpha = self.smoothed_alphas.get(cand.object_id, 0.0)
            alpha_raw = compute_alpha(
                raw_conf, self.alpha_method, self.alpha_min, self.alpha_max)

            # No human input → alpha based on confidence threshold (like VOSA)
            if not self.human_input_active:
                if raw_conf > 0.4:
                    alpha_raw = 1.0
                else:
                    alpha_raw = 0.0

            smoothed_alpha = ema_smooth(alpha_raw, prev_alpha, self.ema_tau)
            self.smoothed_alphas[cand.object_id] = smoothed_alpha

            score = IntentScore()
            score.object_id = cand.object_id
            score.raw_confidence = raw_conf
            score.smoothed_confidence = smoothed_alpha  # Used as smoothed score
            score.cosine_similarity = cos_sim
            score.distance_score = float(math.exp(-dist))
            score.alpha = smoothed_alpha
            score.direction = Vector3(
                x=float(direction[0]),
                y=float(direction[1]),
                z=float(direction[2]))
            score.distance = dist

            scores.scores.append(score)

        # Goal inference via softmax (faithful to VOSA infer_goal)
        inferred_idx, inferred_conf = infer_goal(raw_confidences)
        if inferred_idx >= 0:
            scores.inferred_target_id = candidates[inferred_idx].object_id
            scores.inferred_confidence = inferred_conf
            scores.inferred_index = inferred_idx
        else:
            scores.inferred_target_id = ''
            scores.inferred_confidence = 0.0
            scores.inferred_index = -1

        self.intent_pub.publish(scores)

        # Publish alpha of inferred target
        if inferred_idx >= 0 and inferred_idx < len(scores.scores):
            alpha_msg = Float32()
            alpha_msg.data = scores.scores[inferred_idx].alpha
            self.alpha_pub.publish(alpha_msg)

        # Visualization
        self._publish_markers(scores, candidates)

    def _publish_markers(self, scores: IntentScoreArray,
                         candidates: list):
        """Publish intent visualization markers."""
        markers = MarkerArray()

        # Delete old
        del_marker = Marker()
        del_marker.action = Marker.DELETEALL
        del_marker.header = scores.header
        del_marker.ns = 'vosa_intent'
        markers.markers.append(del_marker)

        for i, (score, cand) in enumerate(zip(scores.scores, candidates)):
            is_target = (score.object_id == scores.inferred_target_id)

            # Arrow from EE to object
            arrow = Marker()
            arrow.header = scores.header
            arrow.ns = 'vosa_intent'
            arrow.id = i * 3
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD

            start = Point(
                x=float(self.ee_position[0]),
                y=float(self.ee_position[1]),
                z=float(self.ee_position[2]))
            end = Point(
                x=cand.position.x,
                y=cand.position.y,
                z=cand.position.z)
            arrow.points = [start, end]

            arrow.scale = Vector3(x=0.008, y=0.015, z=0.02)

            if is_target:
                arrow.color = ColorRGBA(r=1.0, g=0.5, b=0.0, a=0.9)  # Orange
            else:
                arrow.color = ColorRGBA(r=0.3, g=0.3, b=0.8, a=0.4)  # Faded blue

            arrow.lifetime.sec = 0
            arrow.lifetime.nanosec = int(0.15 * 1e9)
            markers.markers.append(arrow)

            # Confidence label
            label = Marker()
            label.header = scores.header
            label.ns = 'vosa_intent'
            label.id = i * 3 + 1
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position = Point(
                x=cand.position.x,
                y=cand.position.y,
                z=cand.position.z + 0.08)
            label.pose.orientation.w = 1.0
            label.scale.z = 0.02
            label.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            label.text = (
                f'{score.object_id}\n'
                f'conf={score.raw_confidence:.2f} '
                f'α={score.alpha:.2f}')
            label.lifetime.sec = 0
            label.lifetime.nanosec = int(0.15 * 1e9)
            markers.markers.append(label)

            # Target highlight sphere
            if is_target:
                sphere = Marker()
                sphere.header = scores.header
                sphere.ns = 'vosa_intent'
                sphere.id = i * 3 + 2
                sphere.type = Marker.SPHERE
                sphere.action = Marker.ADD
                sphere.pose.position = cand.position
                sphere.pose.orientation.w = 1.0
                sphere.scale = Vector3(x=0.06, y=0.06, z=0.06)
                sphere.color = ColorRGBA(r=1.0, g=0.5, b=0.0, a=0.3)
                sphere.lifetime.sec = 0
                sphere.lifetime.nanosec = int(0.15 * 1e9)
                markers.markers.append(sphere)

        # Joystick direction arrow (green)
        if self.human_input_active:
            joy_arrow = Marker()
            joy_arrow.header = scores.header
            joy_arrow.ns = 'vosa_intent'
            joy_arrow.id = 9000
            joy_arrow.type = Marker.ARROW
            joy_arrow.action = Marker.ADD
            ee_pt = Point(
                x=float(self.ee_position[0]),
                y=float(self.ee_position[1]),
                z=float(self.ee_position[2]))
            joy_end = Point(
                x=float(self.ee_position[0] + self.human_direction[0] * 0.15),
                y=float(self.ee_position[1] + self.human_direction[1] * 0.15),
                z=float(self.ee_position[2] + self.human_direction[2] * 0.15))
            joy_arrow.points = [ee_pt, joy_end]
            joy_arrow.scale = Vector3(x=0.01, y=0.02, z=0.025)
            joy_arrow.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=0.9)
            joy_arrow.lifetime.sec = 0
            joy_arrow.lifetime.nanosec = int(0.15 * 1e9)
            markers.markers.append(joy_arrow)

        self.marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = IntentEstimatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
