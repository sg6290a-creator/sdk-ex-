#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arm_launch = os.path.join(
        get_package_share_directory('arm_sdk'),
        'launch',
        'arm.launch.py',
    )
    mobile_launch = os.path.join(
        get_package_share_directory('mobile_sdk'),
        'launch',
        'mobile.launch.py',
    )

    declared_arguments = [
        DeclareLaunchArgument('mobile_port_front', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('mobile_port_rear', default_value='/dev/ttyUSB1'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('enable_arm_teleop', default_value='true'),
    ]

    mobile_system = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(mobile_launch),
        launch_arguments={
            'namespace': 'mobile',
            'controller_manager_name': '/mobile/controller_manager',
            'frame_prefix': '',
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'port_front': LaunchConfiguration('mobile_port_front'),
            'port_rear': LaunchConfiguration('mobile_port_rear'),
        }.items(),
    )

    arm_system = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(arm_launch),
        launch_arguments={
            'namespace': 'arm',
            'controller_manager_name': '/arm/controller_manager',
            'frame_prefix': '',
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'auto_home': 'false',
            'rviz': 'false',
        }.items(),
    )

    arm_teleop = GroupAction(
        actions=[
            TimerAction(
                period=4.0,
                actions=[
                    Node(
                        package='arm_sdk',
                        executable='arm_teleop.py',
                        name='arm_teleop',
                        output='screen',
                    )
                ],
            )
        ],
        condition=IfCondition(LaunchConfiguration('enable_arm_teleop')),
    )

    return LaunchDescription(
        declared_arguments
        + [
            mobile_system,
            arm_system,
            arm_teleop,
        ]
    )
