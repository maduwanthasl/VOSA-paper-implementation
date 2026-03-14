#!/usr/bin/env python3
"""
VOSA Autonomy Launch (without robot adapter)

Launches perception + intent + arbitration for testing the
VOSA algorithm in simulation or with mock data.

Usage:
    ros2 launch vosa_launch vosa_autonomy.launch.py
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
        Node(
            package='vosa_intent',
            executable='intent_estimator',
            name='vosa_intent_estimator',
            parameters=[vosa_params],
            additional_env=fastrtps_env,
            output='screen',
        ),
        Node(
            package='vosa_arbitration',
            executable='arbitration',
            name='vosa_arbitration',
            parameters=[vosa_params],
            additional_env=fastrtps_env,
            output='screen',
        ),
        Node(
            package='vosa_arbitration',
            executable='task_state_machine',
            name='vosa_task_state_machine',
            parameters=[vosa_params],
            additional_env=fastrtps_env,
            output='screen',
        ),
    ])
