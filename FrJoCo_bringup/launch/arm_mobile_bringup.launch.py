#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    arm_mobile_bringup = os.path.join(
        get_package_share_directory('frjoco_bringup'),
        'launch',
        'arm_mobile',
        'bringup.launch.py',
    )

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(arm_mobile_bringup),
        ),
    ])
