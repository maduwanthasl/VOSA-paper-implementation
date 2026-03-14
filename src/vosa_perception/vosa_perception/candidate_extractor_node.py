#!/usr/bin/env python3
"""
VOSA Candidate Extractor Node

Converts rp_pro perception pipeline outputs (PoseArray centroids + KeyValue metadata)
into VOSA ObjectCandidateArray messages.

This replaces the official VOSA pipeline of:
  BackgroundFilter → BoxedFilter → clustering.py → centroids

Instead, we consume the outputs of rp_pro's:
  YOLO11 → bbox_depth_to_3d → /object_centroids (PoseArray in 'root' frame)
                             → /object_list (KeyValue: "label=class,conf=0.XX")

Reference: VOSA repo clustering.py — KMeans on filtered point cloud
Our approach: Direct consumption of YOLO-detected 3D centroids (more robust)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from geometry_msgs.msg import PoseArray, Point, Vector3
from diagnostic_msgs.msg import KeyValue
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA

from vosa_interfaces.msg import ObjectCandidate, ObjectCandidateArray

import re
from collections import defaultdict


class CandidateExtractorNode(Node):
    """
    Subscribes to rp_pro's perception outputs and produces VOSA ObjectCandidateArray.

    Input topics (from rp_pro):
        /object_centroids   (geometry_msgs/PoseArray)   — 3D centroids in base frame
        /object_list        (diagnostic_msgs/KeyValue)  — Per-object metadata

    Output topics:
        /vosa/object_candidates  (vosa_interfaces/ObjectCandidateArray)
        /vosa/candidate_markers  (visualization_msgs/MarkerArray)
    """

    def __init__(self):
        super().__init__('vosa_candidate_extractor')

        # Parameters
        self.declare_parameter('base_frame', 'root')
        self.declare_parameter('min_confidence', 0.5)
        self.declare_parameter('max_distance', 2.0)
        self.declare_parameter('min_distance', 0.05)
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('centroid_topic', '/object_centroids')
        self.declare_parameter('object_list_topic', '/object_list')
        self.declare_parameter('workspace_x_min', -0.5)
        self.declare_parameter('workspace_x_max', 1.0)
        self.declare_parameter('workspace_y_min', -0.5)
        self.declare_parameter('workspace_y_max', 0.5)
        self.declare_parameter('workspace_z_min', -0.1)
        self.declare_parameter('workspace_z_max', 0.6)

        self.base_frame = self.get_parameter('base_frame').value
        self.min_confidence = self.get_parameter('min_confidence').value
        self.max_distance = self.get_parameter('max_distance').value
        self.min_distance = self.get_parameter('min_distance').value

        # Workspace bounds (Mico-specific, configurable)
        self.ws_bounds = {
            'x': (self.get_parameter('workspace_x_min').value,
                  self.get_parameter('workspace_x_max').value),
            'y': (self.get_parameter('workspace_y_min').value,
                  self.get_parameter('workspace_y_max').value),
            'z': (self.get_parameter('workspace_z_min').value,
                  self.get_parameter('workspace_z_max').value),
        }

        # State
        self.latest_centroids = None
        self.object_metadata = {}  # object_id -> {class_name, confidence}
        self._class_counters = defaultdict(int)

        # Subscribers
        centroid_topic = self.get_parameter('centroid_topic').value
        object_list_topic = self.get_parameter('object_list_topic').value

        self.centroid_sub = self.create_subscription(
            PoseArray, centroid_topic,
            self.centroid_callback, 10)

        self.object_list_sub = self.create_subscription(
            KeyValue, object_list_topic,
            self.object_list_callback, 10)

        # Publishers
        self.candidate_pub = self.create_publisher(
            ObjectCandidateArray, '/vosa/object_candidates', 10)

        self.marker_pub = self.create_publisher(
            MarkerArray, '/vosa/candidate_markers', 10)

        self.get_logger().info(
            f'VOSA Candidate Extractor initialized — '
            f'base_frame={self.base_frame}, '
            f'listening to {centroid_topic} and {object_list_topic}')

    def object_list_callback(self, msg: KeyValue):
        """Parse metadata from bbox_depth_to_3d's KeyValue messages.

        Format: key="object_N", value="label=bottle,conf=0.85"
        """
        try:
            parts = dict(item.split('=') for item in msg.value.split(','))
            class_name = parts.get('label', 'unknown')
            confidence = float(parts.get('conf', '0.0'))

            self.object_metadata[msg.key] = {
                'class_name': class_name,
                'confidence': confidence,
            }
        except (ValueError, KeyError) as e:
            self.get_logger().debug(f'Could not parse object metadata: {e}')

    def centroid_callback(self, msg: PoseArray):
        """Convert PoseArray centroids to ObjectCandidateArray."""
        self.latest_centroids = msg
        self._class_counters.clear()

        candidates = ObjectCandidateArray()
        candidates.header = msg.header
        candidates.header.frame_id = self.base_frame

        for i, pose in enumerate(msg.poses):
            p = pose.position

            # Workspace bounds filtering
            if not self._in_workspace(p.x, p.y, p.z):
                continue

            # Distance filtering
            dist = (p.x**2 + p.y**2 + p.z**2) ** 0.5
            if dist < self.min_distance or dist > self.max_distance:
                continue

            # Get metadata for this object
            meta_key = f'object_{i}'
            meta = self.object_metadata.get(meta_key, {})
            class_name = meta.get('class_name', f'object')
            confidence = meta.get('confidence', 0.0)

            # Filter by confidence
            if confidence < self.min_confidence and confidence > 0.0:
                continue

            # Generate unique ID
            count = self._class_counters[class_name]
            self._class_counters[class_name] += 1
            object_id = f'{class_name}_{count}'

            candidate = ObjectCandidate()
            candidate.header = msg.header
            candidate.object_id = object_id
            candidate.class_name = class_name
            candidate.confidence = confidence
            candidate.position = Point(x=p.x, y=p.y, z=p.z)
            candidate.bbox_size = Vector3(x=0.05, y=0.05, z=0.05)

            candidates.candidates.append(candidate)

        self.candidate_pub.publish(candidates)
        self._publish_markers(candidates)

    def _in_workspace(self, x, y, z):
        """Check if point is within configured workspace bounds."""
        return (self.ws_bounds['x'][0] <= x <= self.ws_bounds['x'][1] and
                self.ws_bounds['y'][0] <= y <= self.ws_bounds['y'][1] and
                self.ws_bounds['z'][0] <= z <= self.ws_bounds['z'][1])

    def _publish_markers(self, candidates: ObjectCandidateArray):
        """Publish RViz markers for all candidates."""
        marker_array = MarkerArray()

        # Delete old markers first
        delete_marker = Marker()
        delete_marker.action = Marker.DELETEALL
        delete_marker.header = candidates.header
        delete_marker.ns = 'vosa_candidates'
        marker_array.markers.append(delete_marker)

        for i, cand in enumerate(candidates.candidates):
            # Sphere marker for position
            sphere = Marker()
            sphere.header = candidates.header
            sphere.ns = 'vosa_candidates'
            sphere.id = i * 2
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position = cand.position
            sphere.pose.orientation.w = 1.0
            sphere.scale = Vector3(x=0.04, y=0.04, z=0.04)
            sphere.color = ColorRGBA(r=0.2, g=0.8, b=0.2, a=0.9)
            sphere.lifetime.sec = 1
            marker_array.markers.append(sphere)

            # Text label
            text = Marker()
            text.header = candidates.header
            text.ns = 'vosa_candidates'
            text.id = i * 2 + 1
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position = Point(
                x=cand.position.x,
                y=cand.position.y,
                z=cand.position.z + 0.06)
            text.pose.orientation.w = 1.0
            text.scale.z = 0.025
            text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            text.text = f'{cand.object_id} ({cand.confidence:.2f})'
            text.lifetime.sec = 1
            marker_array.markers.append(text)

        self.marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = CandidateExtractorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
