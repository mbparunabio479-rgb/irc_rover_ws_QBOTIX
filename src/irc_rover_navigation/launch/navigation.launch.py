#!/usr/bin/env python3
"""
IRC RO4 Navigation Launch File
===============================
Launches the complete autonomous navigation stack for the RO4 rover:
  1. robot_state_publisher  — final URDF with mesh path correction
  2. joint_state_publisher  — publishes zero joint states for static-display joints
  3. tf_bridge node         — static transform: robot → base_link  (connects
                              FAST-LIO-SAM corrected body frame to URDF chassis frame)
  4. pointcloud_to_laserscan — converts /cloud_registered → /scan for costmaps
  5. Nav2 lifecycle nodes   — BT navigator, controller, planner, costmaps, etc.

Does NOT launch:
  - Livox driver (assumed already running externally)
  - FAST-LIO (assumed already running externally)
  - FAST-LIO-SAM (assumed already running externally)
  - OctoMap (assumed already running externally)
  - AMCL (localization from FAST-LIO-SAM TF, not AMCL)
  - Motor interface (disconnected for safety)

Usage:
  ros2 launch irc_rover_navigation navigation.launch.py

Optional args:
  params_file:=<path>    Override Nav2 params YAML path
  log_level:=info        Log level
"""

import os
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    # ---------- directories ----------
    nav_pkg = get_package_share_directory('irc_rover_navigation')
    desc_pkg = get_package_share_directory('irc_rover_final_description')
    nav2_bringup_pkg = get_package_share_directory('nav2_bringup')

    # ---------- launch arguments ----------
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(nav_pkg, 'config', 'nav2_params_rover.yaml'),
        description='Full path to the Nav2 parameter file'
    )
    log_level_arg = DeclareLaunchArgument(
        'log_level',
        default_value='info',
        description='Log level (debug, info, warn, error)'
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock'
    )
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='false',
        description='Whether to launch RViz'
    )
    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=os.path.join(nav_pkg, 'config', 'rover_navigation.rviz'),
        description='Full path to RViz config'
    )

    params_file = LaunchConfiguration('params_file')
    log_level = LaunchConfiguration('log_level')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')

    # ---------- robot description (final URDF with path fix) ----------
    urdf_file = os.path.join(
        desc_pkg,
        'rover_final_assembly_urdf',
        'rover_final_assembly_final.urdf'
    )
    meshes_dir = os.path.join(
        desc_pkg, 'rover_final_assembly_urdf', 'meshes'
    )
    with open(urdf_file, 'r', encoding='utf-8') as f:
        robot_description_raw = f.read()

    # Fix hardcoded /home/aruna/ mesh paths → installed package meshes dir
    robot_description = re.sub(
        r'file://[^"]+/meshes/',
        'file://' + meshes_dir + '/',
        robot_description_raw
    )

    # ---------- robot_state_publisher ----------
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
                # Publish at 50 Hz for responsive TF
                'publish_frequency': 50.0,
            }
        ],
        arguments=['--ros-args', '--log-level', log_level],
    )

    # ---------- joint_state_publisher (zeros for all movable joints) ----------
    # Required so robot_state_publisher can publish TF for non-fixed joints.
    # In actual operation these should come from the motor controller feedback.
    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[
            {
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
            }
        ],
    )

    # ---------- TF bridge: robot → base_link ----------
    # FAST-LIO-SAM publishes the corrected body pose as frame "robot".
    # The URDF tree is rooted at "base_link".
    # This static transform connects them with a zero offset,
    # on the justified assumption that FAST-LIO's IMU body frame is
    # co-located with base_link (both at chassis centre of mass).
    #
    # IMPORTANT: Validate this alignment once sensors are running by
    # checking that /cloud_registered points align with the robot mesh in RViz.
    # If there is a measured offset, update xyz/rpy below.
    tf_bridge_robot_to_base_link = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_bridge_robot_to_base_link',
        output='screen',
        arguments=[
            '--frame-id', 'robot',
            '--child-frame-id', 'base_link',
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.0',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
        ],
    )

    # ---------- pointcloud_to_laserscan ----------
    # Converts /cloud_registered (PointCloud2, in camera_init frame) to /scan
    # so that Nav2 costmap layers configured for LaserScan can observe obstacles.
    # Height filter: 0.1 m min (ground clearance) to 1.5 m max (obstacle height).
    # Note: cloud_registered is in camera_init frame; we let the costmap use the
    # transform from camera_init to robot frames via the TF tree.
    pointcloud_to_laserscan_node = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        output='screen',
        remappings=[
            ('cloud_in', '/cloud_registered'),
            ('scan', '/scan'),
        ],
        parameters=[{
            'target_frame': 'base_link',   # Project into base_link frame
            'transform_tolerance': 0.5,
            'min_height': 0.10,            # Ignore ground returns
            'max_height': 1.50,            # Obstacle max height
            'angle_min': -3.14159,
            'angle_max':  3.14159,
            'angle_increment': 0.01745,    # ~1 deg resolution
            'scan_time': 0.1,
            'range_min': 0.85,            # Ignore returns within rover radius (0.828m)
            'range_max': 20.0,
            'use_inf': True,
            'inf_epsilon': 1.0,
        }],
    )

    # ---------- Nav2 bringup ----------
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_pkg, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'params_file': params_file,
            'use_sim_time': use_sim_time,
            'log_level': log_level,
            'use_composition': 'False',    # Non-composed for easier debugging
            'use_respawn': 'True',         # Respawn crashed nodes
        }.items(),
    )

    # ---------- RViz2 ----------
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        condition=IfCondition(use_rviz),
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    return LaunchDescription([
        # Args
        params_file_arg,
        log_level_arg,
        use_sim_time_arg,
        use_rviz_arg,
        rviz_config_arg,

        # Nodes
        robot_state_publisher_node,
        joint_state_publisher_node,
        tf_bridge_robot_to_base_link,
        pointcloud_to_laserscan_node,

        # Nav2
        nav2_bringup,

        # RViz
        rviz_node,
    ])

