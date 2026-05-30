import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    odom_topic  = LaunchConfiguration('odom_topic')
    cloud_topic = LaunchConfiguration('cloud_topic')
    frame_id    = LaunchConfiguration('frame_id')

    map_size_x  = LaunchConfiguration('map_size_x')
    map_size_y  = LaunchConfiguration('map_size_y')
    map_size_z  = LaunchConfiguration('map_size_z')

    max_vel = LaunchConfiguration('max_vel')
    max_acc = LaunchConfiguration('max_acc')
    planning_horizon = LaunchConfiguration('planning_horizon')

    declare = [
        DeclareLaunchArgument('odom_topic',  default_value='/Odometry'),
        DeclareLaunchArgument('cloud_topic', default_value='/cloud_registered'),
        DeclareLaunchArgument('frame_id',    default_value='camera_init'),  # 你的FAST-LIO world frame

        DeclareLaunchArgument('map_size_x', default_value='42.0'),
        DeclareLaunchArgument('map_size_y', default_value='30.0'),
        DeclareLaunchArgument('map_size_z', default_value='5.0'),

        DeclareLaunchArgument('max_vel', default_value='2.0'),
        DeclareLaunchArgument('max_acc', default_value='3.0'),
        DeclareLaunchArgument('planning_horizon', default_value='7.5'),
    ]

    ego = Node(
        package='ego_planner',
        executable='ego_planner_node',
        name='ego_planner_node',
        output='screen',

        # 关键：目标输入用“干净话题”避免 /clicked_point 冲突
        remappings=[
            ('odom_world', odom_topic),
            ('grid_map/odom', odom_topic),
            ('grid_map/cloud', cloud_topic),

            # 目标输入：EGO内部通常订阅 goal_point（PointStamped）
            ('goal_point', '/ego_goal_point'),
        ],

        # 关键：只给实机必要参数（其余用仓库默认）
        parameters=[
            # FSM：允许接收目标点
            {'fsm/flight_type': 1},               # 让它按“点目标规划”逻辑走（比2更适合实机单机）
            {'fsm/planning_horizon': planning_horizon},
            {'fsm/thresh_replan_time': 0.5},
            {'fsm/realworld_experiment': True},   # 实机建议 True
            {'fsm/fail_safe': True},

            # Grid map：LiDAR-only
            {'grid_map/frame_id': frame_id},
            {'grid_map/pose_type': 1},            # 用 odom/world
            {'grid_map/resolution': 0.1},
            {'grid_map/map_size_x': map_size_x},
            {'grid_map/map_size_y': map_size_y},
            {'grid_map/map_size_z': map_size_z},

            # 关键：关闭深度滤波/深度链路相关逻辑
            {'grid_map/use_depth_filter': False},

            {'grid_map/local_update_range_x': 5.5},
            {'grid_map/local_update_range_y': 5.5},
            {'grid_map/local_update_range_z': 4.5},
            {'grid_map/obstacles_inflation': 0.10},
            {'grid_map/min_ray_length': 0.1},
            {'grid_map/max_ray_length': 5.0},

            # Planner manager
            {'manager/max_vel': max_vel},
            {'manager/max_acc': max_acc},
            {'manager/planning_horizon': planning_horizon},

            # B-spline limits
            {'bspline/limit_vel': max_vel},
            {'bspline/limit_acc': max_acc},
        ]
    )

    ld = LaunchDescription()
    for a in declare:
        ld.add_action(a)
    ld.add_action(ego)
    return ld