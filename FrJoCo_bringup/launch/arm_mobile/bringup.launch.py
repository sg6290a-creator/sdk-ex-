#!/usr/bin/env python3

import os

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
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    current_dir = os.path.dirname(os.path.abspath(__file__))
    web_launch = os.path.join(
        get_package_share_directory('robot_web_interface'),
        'launch',
        'web_interface.launch.py',
    )

    declared_arguments = [
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('enable_ekf', default_value='true'),
        DeclareLaunchArgument('enable_nav2', default_value='true'),
        DeclareLaunchArgument('enable_web', default_value='true'),
        DeclareLaunchArgument('enable_arm_teleop', default_value='true'),
        DeclareLaunchArgument('mobile_port_front', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('mobile_port_rear', default_value='/dev/ttyUSB1'),
    ]

    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(current_dir, 'moveit.launch.py')),
        launch_arguments={
            'rviz': LaunchConfiguration('rviz'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'mobile_port_front': LaunchConfiguration('mobile_port_front'),
            'mobile_port_rear': LaunchConfiguration('mobile_port_rear'),
            'enable_arm_teleop': LaunchConfiguration('enable_arm_teleop'),
        }.items(),
    )

    navigation_launch = TimerAction(
        period=3.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(current_dir, 'navigation.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'enable_ekf': LaunchConfiguration('enable_ekf'),
                    'enable_nav2': LaunchConfiguration('enable_nav2'),
                    'rviz': 'false',
                }.items(),
            )
        ],
    )

    web_interface = GroupAction(
        actions=[
            TimerAction(
                period=8.0,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(web_launch)
                    )
                ],
            )
        ],
        condition=IfCondition(LaunchConfiguration('enable_web')),
    )

    return LaunchDescription(
        declared_arguments
        + [
            moveit_launch,
            navigation_launch,
            web_interface,
        ]
    )
