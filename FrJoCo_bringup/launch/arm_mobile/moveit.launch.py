#!/usr/bin/env python3

import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    with open(absolute_file_path, 'r', encoding='utf-8') as file_handle:
        return yaml.safe_load(file_handle)


def build_arm_only_controllers(moveit_ctrl_yaml):
    controller_manager_name = moveit_ctrl_yaml.get(
        'moveit_controller_manager',
        'moveit_simple_controller_manager/MoveItSimpleControllerManager',
    )
    simple_manager = moveit_ctrl_yaml.get('moveit_simple_controller_manager', {})
    controller_names = [
        controller_name
        for controller_name in simple_manager.get('controller_names', [])
        if controller_name != 'gripper_controller'
    ]

    arm_only_simple_manager = {'controller_names': controller_names}
    for controller_name in controller_names:
        if controller_name in simple_manager:
            arm_only_simple_manager[controller_name] = simple_manager[controller_name]

    return {
        'moveit_simple_controller_manager': arm_only_simple_manager,
        'moveit_controller_manager': controller_manager_name,
    }


def generate_launch_description():
    current_dir = os.path.dirname(os.path.abspath(__file__))
    moveit_config_pkg = get_package_share_directory('mobile_manipulator_moveit_config')

    declared_arguments = [
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('mobile_port_front', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('mobile_port_rear', default_value='/dev/ttyUSB1'),
        DeclareLaunchArgument('enable_arm_teleop', default_value='true'),
    ]

    rviz_arg = LaunchConfiguration('rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')

    sdk_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(current_dir, 'sdk.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'mobile_port_front': LaunchConfiguration('mobile_port_front'),
            'mobile_port_rear': LaunchConfiguration('mobile_port_rear'),
            'enable_arm_teleop': LaunchConfiguration('enable_arm_teleop'),
        }.items(),
    )

    urdf_path = os.path.join(
        moveit_config_pkg,
        'urdf',
        'mobile_manipulator_moveit.urdf',
    )
    with open(urdf_path, 'r', encoding='utf-8') as file_handle:
        robot_description = {'robot_description': file_handle.read()}

    srdf_path = os.path.join(
        moveit_config_pkg,
        'config',
        'mobile_manipulator.srdf',
    )
    with open(srdf_path, 'r', encoding='utf-8') as file_handle:
        robot_description_semantic = {'robot_description_semantic': file_handle.read()}

    kinematics_yaml = load_yaml(
        'mobile_manipulator_moveit_config',
        'config/kinematics.yaml',
    )
    joint_limits_yaml = load_yaml(
        'mobile_manipulator_moveit_config',
        'config/joint_limits.yaml',
    )
    ompl_yaml = load_yaml(
        'mobile_manipulator_moveit_config',
        'config/ompl_planning.yaml',
    )
    moveit_ctrl_yaml = load_yaml(
        'mobile_manipulator_moveit_config',
        'config/moveit_controllers.yaml',
    )

    robot_description_kinematics = {'robot_description_kinematics': kinematics_yaml}
    robot_description_planning = {'robot_description_planning': joint_limits_yaml}
    moveit_controllers = build_arm_only_controllers(moveit_ctrl_yaml)

    ompl_pipeline = {
        'planning_plugins': ompl_yaml.get(
            'planning_plugins',
            ['ompl_interface/OMPLPlanner'],
        ),
        'request_adapters': ompl_yaml.get('request_adapters', ''),
        'response_adapters': ompl_yaml.get('response_adapters', ''),
    }

    trajectory_execution = {
        'moveit_manage_controllers': False,
        'trajectory_execution.execution_duration_monitoring': False,
        'trajectory_execution.allowed_execution_duration_scaling': 1.5,
        'trajectory_execution.allowed_goal_duration_margin': 1.0,
        'trajectory_execution.allowed_start_tolerance': 0.0,
        'trajectory_execution.wait_for_trajectory_completion_timeout': -1.0,
    }

    planning_scene_monitor = {
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
    }

    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            robot_description_planning,
            ompl_pipeline,
            trajectory_execution,
            planning_scene_monitor,
            moveit_controllers,
            {'use_sim_time': use_sim_time},
        ],
        output='screen',
    )

    rviz_config = os.path.join(moveit_config_pkg, 'config', 'moveit.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            robot_description_planning,
            ompl_pipeline,
            {'use_sim_time': use_sim_time},
        ],
        condition=IfCondition(rviz_arg),
        output='log',
    )

    delayed_move_group = TimerAction(period=8.0, actions=[move_group_node])
    delayed_rviz = TimerAction(period=10.0, actions=[rviz_node])

    return LaunchDescription(
        declared_arguments
        + [
            sdk_launch,
            delayed_move_group,
            delayed_rviz,
        ]
    )
