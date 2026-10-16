#!/usr/bin/env python3
"""
IRC RO4 Sensor & Estimator Launch
===================================
Launches the sensing and mapping stack (without navigation):
  1. Livox MID-360 driver
  2. IMU relay: /livox/imu → /livox/imu_si (g → m/s²)
  3. FAST-LIO (with runtime_config/mid360_imu_si.yaml)
  4. FAST-LIO-SAM
  5. OctoMap server

This launch is separate from navigation.launch.py so each layer
can be started, tested, and restarted independently.

Usage:
  ros2 launch irc_rover_navigation sensors.launch.py

Optional args:
  fastlio_config_path:=<dir>    Directory containing FAST-LIO config YAML
  fastlio_config_file:=<file>   FAST-LIO config YAML filename
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


# Default FAST-LIO config uses the runtime copy with /livox/imu_si
_RUNTIME_CONFIG_DIR = '/home/rover2027/irc_rover_ws/runtime_config'
_FASTLIO_CONFIG_FILE = 'mid360_imu_si.yaml'


def generate_launch_description():

    fastlio_config_path_arg = DeclareLaunchArgument(
        'fastlio_config_path',
        default_value=_RUNTIME_CONFIG_DIR,
        description='Directory containing the FAST-LIO config YAML'
    )
    fastlio_config_file_arg = DeclareLaunchArgument(
        'fastlio_config_file',
        default_value=_FASTLIO_CONFIG_FILE,
        description='FAST-LIO config YAML file name'
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock'
    )

    fastlio_config_path = LaunchConfiguration('fastlio_config_path')
    fastlio_config_file = LaunchConfiguration('fastlio_config_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # ---------- IMU relay: converts /livox/imu (g) → /livox/imu_si (m/s²) ----------
    # The relay multiplies linear_acceleration by 9.80665 and preserves
    # angular_velocity and all header fields. Topic: /livox/imu_si.
    imu_relay_node = Node(
        package='irc_rover_navigation',
        executable='imu_unit_relay',
        name='livox_imu_relay',
        output='screen',
        remappings=[
            ('imu_in', '/livox/imu'),
            ('imu_out', '/livox/imu_si'),
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # ---------- FAST-LIO (lidar-inertial odometry) ----------
    # Subscribes: /livox/lidar, /livox/imu_si
    # Publishes:  /Odometry (frame: camera_init → body)
    #             /cloud_registered (frame: camera_init)
    #             TF: camera_init → body
    fastlio_node = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        name='fastlio_mapping',
        output='screen',
        parameters=[
            PathJoinSubstitution([fastlio_config_path, fastlio_config_file]),
            {'use_sim_time': use_sim_time},
        ],
    )

    # ---------- FAST-LIO-SAM (loop-closure & global map correction) ----------
    # Subscribes: /Odometry, /cloud_registered
    # Publishes:  TF: map → robot
    #             TF: map → camera_init
    #             /corrected_odom, /ori_odom (PointCloud2 paths)
    fastlio_sam_node = Node(
        package='fast_lio_sam',
        executable='fast_lio_sam_node',
        name='fast_lio_sam_node',
        output='screen',
        parameters=[
            PathJoinSubstitution([
                get_package_share_directory('fast_lio_sam'),
                'config',
                'config_ros2.yaml'
            ]),
            {'use_sim_time': use_sim_time},
        ],
        remappings=[
            ('/Odometry', '/Odometry'),
            ('/cloud_registered', '/cloud_registered'),
        ],
    )

    # ---------- OctoMap server ----------
    # Subscribes: /cloud_registered (PointCloud2, frame: camera_init)
    # Publishes:  /projected_map (OccupancyGrid, frame: camera_init)
    #             /octomap_binary, /octomap_full
    octomap_node = Node(
        package='octomap_server',
        executable='octomap_server_node',
        name='octomap_server',
        output='screen',
        remappings=[
            ('cloud_in', '/cloud_registered'),
        ],
        parameters=[{
            'resolution': 0.10,            # 10 cm voxels
            'frame_id': 'map',             # Publish in nav map frame; OctoMap transforms via map→camera_init TF
            'sensor_model.max_range': 15.0,  # MID-360 reliable range
            'sensor_model.hit': 0.7,
            'sensor_model.miss': 0.4,
            'sensor_model.min': 0.12,
            'sensor_model.max': 0.97,
            'latch': False,
            'filter_ground': True,
            'ground_filter.distance': 0.04,
            'ground_filter.angle': 0.15,
            'ground_filter.plane_distance': 0.07,
            'pointcloud_min_z': -0.40,
            'pointcloud_max_z': 3.0,
            'occupancy_min_z': -0.30,      # Only project obstacles above ground clearance (ground is ~ -0.63m)
            'occupancy_max_z': 1.8,        # Only project up to rover + obstacle height
            'use_sim_time': False,         # Always real time for OctoMap
        }],
    )

    return LaunchDescription([
        fastlio_config_path_arg,
        fastlio_config_file_arg,
        use_sim_time_arg,
        imu_relay_node,
        fastlio_node,
        fastlio_sam_node,
        octomap_node,
    ])

