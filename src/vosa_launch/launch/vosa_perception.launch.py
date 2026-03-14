#!/usr/bin/env python3
"""
VOSA Perception-Only Launch

Launches only the perception subsystem (candidate extractor).
Useful for testing perception independently.

Assumes rp_pro's yolo11_ros2, bbox_depth_to_3d, and scene_graph_builder
are already running.

Usage:
    ros2 launch vosa_launch vosa_perception.launch.py
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('vosa_launch')
    vosa_params = os.path.join(pkg_dir, 'config', 'vosa_params.yaml')

    fastrtps_env = {
        'FASTRTPS_DEFAULT_PROFILES_FILE':
            os.path.expanduser('~/rp_pro/fastrtps_no_shm.xml'),
        'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
    }

    return LaunchDescription([
        Node(
            package='vosa_perception',
            executable='candidate_extractor',
            name='vosa_candidate_extractor',
            parameters=[vosa_params],
            additional_env=fastrtps_env,
            output='screen',
        ),
    ])
