#!/usr/bin/env python3
"""
统一启动文件 - 启动所有VibeCoding无人机控制节点
依赖关系：
  1. livox_ros_driver2 发布 /livox/imu, /livox/lidar
  2. ego_frame_rectify (livox_input_rectify_node) 转换 /livox/imu -> /livox/imu_rect, /livox/lidar -> /livox/lidar_rect
  3. FAST-LIO 发布 /cloud_registered (PointCloud2), /Odometry
  4. ego_frame_rectify (rectify_frame_node) 转换 /Odometry -> /ego_odom, /cloud_registered -> /ego_cloud
  5. ego_bridge/odom_to_pose 转换 /Odometry -> /grid_map/pose (可选)
  6. vibecoding 节点订阅上述话题

注意：vibecoding 中的 /livox/imu_rect 订阅已改为 QoS BEST_EFFORT 以匹配 livox 发布风格
      sensor_sync_node 改订阅 /cloud_registered (PointCloud2) 而非 /livox/lidar_rect (CustomMsg)
"""

import os
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """生成启动描述"""

    nodes = [
        # ========================================
        # 第一层：传感器原始数据 (Livox 驱动)
        # ========================================

        # ========================================
        # 第二层：传感器数据校正 (ego_frame_rectify)
        # 注意：这些节点必须在 vibecoding 之前启动
        # ========================================

        # 2.1 Livox 输入校正节点
        #    输入: /livox/imu (Imu), /livox/lidar (CustomMsg)
        #    输出: /livox/imu_rect (Imu), /livox/lidar_rect (CustomMsg)
        Node(
            package='ego_frame_rectify',
            executable='livox_input_rectify_node',
            name='livox_input_rectify_node',
            output='screen',
            parameters=[{
                'input_imu_topic': '/livox/imu',
                'output_imu_topic': '/livox/imu_rect',
                'input_lidar_topic': '/livox/lidar',
                'output_lidar_topic': '/livox/lidar_rect',
                'output_imu_frame': 'livox_imu_rect',
                'output_lidar_frame': 'livox_lidar_rect',
                'roll': 0.0,
                'pitch': -0.441,
                'yaw': 3.1415926,
            }]
        ),

        # 2.2 坐标系校正节点
        #    输入: /Odometry (FAST-LIO输出), /cloud_registered (FAST-LIO输出)
        #    输出: /ego_odom, /ego_cloud
        Node(
            package='ego_frame_rectify',
            executable='rectify_frame_node',
            name='rectify_frame_node',
            output='screen',
            parameters=[{
                'input_odom_topic': '/Odometry',
                'output_odom_topic': '/ego_odom',
                'input_cloud_topic': '/cloud_registered',
                'output_cloud_topic': '/ego_cloud',
                'input_frame': 'camera_init',
                'output_frame': 'planner_world',
                'tx': 0.0,
                'ty': 0.0,
                'tz': 0.0,
                'roll': 0.0,
                'pitch': 0.0,
                'yaw': 0.0,
            }]
        ),

        # ========================================
        # 第三层：VibeCoding 核心控制节点
        # ========================================

        # 3.1 健康检查节点
        Node(
            package='vibecoding',
            executable='health_check_node',
            name='health_check',
            output='screen',
            parameters=[{'use_sim_time': False}]
        ),

        # 3.2 传感器融合节点
        Node(
            package='vibecoding',
            executable='sensor_sync_node',
            name='sensor_sync',
            output='screen',
            parameters=[{'use_sim_time': False}]
        ),

        # 3.3 飞行控制节点
        Node(
            package='vibecoding',
            executable='flight_control_node',
            name='flight_control',
            output='screen',
            parameters=[{'use_sim_time': False}]
        ),

        # 3.4 云台控制节点
        Node(
            package='vibecoding',
            executable='gimbal_controller_node',
            name='gimbal_controller',
            output='screen',
            parameters=[{'use_sim_time': False}]
        ),

        # 3.5 灯光控制节点
        Node(
            package='vibecoding',
            executable='lights_control_node',
            name='lights_control',
            output='screen',
            parameters=[{'use_sim_time': False}]
        ),

        # 3.6 半自动巡检节点
        Node(
            package='vibecoding',
            executable='semi_autonomous_patrol_node',
            name='semi_autonomous_patrol',
            output='screen',
            parameters=[{'use_sim_time': False}]
        ),
    ]

    return LaunchDescription(nodes)


if __name__ == '__main__':
    print('VibeCoding 启动文件')
    print('=' * 50)
    print('前提条件：')
    print('  1. livox_ros_driver2 节点已运行 (发布 /livox/imu, /livox/lidar)')
    print('  2. FAST-LIO 节点已运行 (发布 /cloud_registered, /Odometry)')
    print('  3. ego_frame_rectify 节点已运行 (livox_input_rectify_node + rectify_frame_node)')
    print()
    print('如果上述节点未运行，请先启动相应的 launch 文件：')
    print('  - livox_ros_driver2 launch')
    print('  - FAST-LIO mapping.launch.py')
    print('  - ego_frame_rectify livox_input.launch.py')
    print('  - ego_frame_rectify rectify.launch.py')
    print('=' * 50)
    from launch import launch
    launch(generate_launch_description())