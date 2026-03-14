#!/usr/bin/env python3
"""
VOSA Full System Launch

Launches the complete VOSA pipeline:
  1. Perception (candidate_extractor)
  2. Intent (intent_estimator)
  3. Arbitration (arbitration + state_machine)
  4. Robot Adapter (mico_command + gripper_controller)
  5. Experiment Logger (optional)

Assumes rp_pro perception stack (yolo11_ros2, bbox_depth_to_3d, scene_graph_builder)
is already running separately.

Usage:
    ros2 launch vosa_launch vosa_full.launch.py
    ros2 launch vosa_launch vosa_full.launch.py with_experiment:=true participant:=P01
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    GroupAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('vosa_launch')

    # Launch arguments
    with_experiment_arg = DeclareLaunchArgument(
        'with_experiment', default_value='false',
        description='Launch experiment logger and trial manager')
    participant_arg = DeclareLaunchArgument(
        'participant', default_value='P00',
        description='Participant ID for experiment logging')
    condition_arg = DeclareLaunchArgument(
        'condition', default_value='vosa',
        description='Experiment condition: no_sa, sa, vosa')

    # Fast-RTPS config (required for rp_pro bridge compatibility)
    fastrtps_env = {
        'FASTRTPS_DEFAULT_PROFILES_FILE':
            os.path.expanduser('~/rp_pro/fastrtps_no_shm.xml'),
        'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
    }

    # Config files
    vosa_params = os.path.join(pkg_dir, 'config', 'vosa_params.yaml')
    mico_params = os.path.join(pkg_dir, 'config', 'mico_adapter.yaml')

    # ── Perception ──
    candidate_extractor = Node(
        package='vosa_perception',
        executable='candidate_extractor',
        name='vosa_candidate_extractor',
        parameters=[vosa_params],
        additional_env=fastrtps_env,
        output='screen',
    )

    # ── Intent ──
    intent_estimator = Node(
        package='vosa_intent',
        executable='intent_estimator',
        name='vosa_intent_estimator',
        parameters=[vosa_params],
        additional_env=fastrtps_env,
        output='screen',
    )

    # ── Arbitration ──
    arbitration = Node(
        package='vosa_arbitration',
        executable='arbitration',
        name='vosa_arbitration',
        parameters=[vosa_params],
        additional_env=fastrtps_env,
        output='screen',
    )

    task_state_machine = Node(
        package='vosa_arbitration',
        executable='task_state_machine',
        name='vosa_task_state_machine',
        parameters=[vosa_params],
        additional_env=fastrtps_env,
        output='screen',
    )

    # ── Robot Adapter ──
    mico_command = Node(
        package='robot_adapter_mico',
        executable='mico_command',
        name='vosa_mico_command',
        parameters=[mico_params],
        additional_env=fastrtps_env,
        output='screen',
    )

    gripper_controller = Node(
        package='robot_adapter_mico',
        executable='gripper_controller',
        name='vosa_gripper_controller',
        parameters=[mico_params],
        additional_env=fastrtps_env,
        output='screen',
    )

    # ── Experiment (optional) ──
    experiment_group = GroupAction(
        condition=IfCondition(LaunchConfiguration('with_experiment')),
        actions=[
            Node(
                package='vosa_experiment',
                executable='experiment_logger',
                name='vosa_experiment_logger',
                parameters=[{
                    'participant_id': LaunchConfiguration('participant'),
                    'condition': LaunchConfiguration('condition'),
                }],
                additional_env=fastrtps_env,
                output='screen',
            ),
            Node(
                package='vosa_experiment',
                executable='trial_manager',
                name='vosa_trial_manager',
                parameters=[{
                    'participant_id': LaunchConfiguration('participant'),
                }],
                additional_env=fastrtps_env,
                output='screen',
            ),
        ],
    )

    return LaunchDescription([
        with_experiment_arg,
        participant_arg,
        condition_arg,
        candidate_extractor,
        intent_estimator,
        arbitration,
        task_state_machine,
        mico_command,
        gripper_controller,
        experiment_group,
    ])
