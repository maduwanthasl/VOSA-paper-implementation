#!/usr/bin/env python3
"""
VOSA Experiment Launch

Full system + experiment logging for user studies.

Usage:
    ros2 launch vosa_launch vosa_experiment.launch.py participant:=P01 condition:=vosa
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_dir = get_package_share_directory('vosa_launch')

    return LaunchDescription([
        DeclareLaunchArgument('participant', default_value='P00'),
        DeclareLaunchArgument('condition', default_value='vosa'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_dir, 'launch', 'vosa_full.launch.py')
            ),
            launch_arguments={
                'with_experiment': 'true',
                'participant': LaunchConfiguration('participant'),
                'condition': LaunchConfiguration('condition'),
            }.items(),
        ),
    ])
