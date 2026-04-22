#!/usr/bin/env python3
"""
Main launch file for traffic robot simulation.
Fully self-contained: no Gazebo needed. All physics, camera, and
visualization run as pure Python ROS 2 nodes.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('traffic_robot_sim')
    urdf_file = os.path.join(pkg_share, 'urdf', 'robot.urdf')
    rviz_config = os.path.join(pkg_share, 'rviz', 'config.rviz')

    # Read URDF content for robot_state_publisher
    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    # ── Args ────────────────────────────────────────────────────────────────
    model_arg = DeclareLaunchArgument(
        'model_path', default_value='',
        description='Path to best_model.h5')

    # ── Synthetic Physics (replaces Gazebo) ──────────────────────────────────
    # Diff-drive kinematics: subscribes to /cmd_vel, publishes /odom
    sim_physics = Node(
        package='traffic_robot_sim',
        executable='sim_physics_node.py',
        name='sim_physics',
        output='screen',
    )

    # ── Robot State Publisher (TF from URDF) ─────────────────────────────────
    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
        }],
    )

    # ── Joint State Publisher (for wheel continuous joints) ───────────────────
    joint_state_pub = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
    )

    # ── Synthetic Camera (generates road + traffic sign images) ──────────────
    sim_camera = Node(
        package='traffic_robot_sim',
        executable='sim_camera_node.py',
        name='sim_camera',
        output='screen',
    )

    # ── Traffic Sign Detector ────────────────────────────────────────────────
    detector = Node(
        package='traffic_robot_sim',
        executable='detector_node.py',
        name='traffic_sign_detector',
        output='screen',
        parameters=[{
            'model_path': LaunchConfiguration('model_path'),
            'confidence_threshold': 0.65,
            'detection_cooldown': 2.0,
        }],
    )

    # ── Visualization Marker Publisher ───────────────────────────────────────
    viz_node = Node(
        package='traffic_robot_sim',
        executable='viz_node.py',
        name='traffic_sign_viz',
        output='screen',
    )

    # ── RViz2 ────────────────────────────────────────────────────────────────
    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
    )

    # ── Robot Controller (delayed 3s to let everything initialize) ──────────
    controller = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='traffic_robot_sim',
                executable='controller_node.py',
                name='robot_controller',
                output='screen',
            )
        ]
    )

    return LaunchDescription([
        model_arg,
        sim_physics,
        robot_state_pub,
        joint_state_pub,
        sim_camera,
        detector,
        viz_node,
        rviz2,
        controller,
    ])
