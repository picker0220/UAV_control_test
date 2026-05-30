import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    odom_topic = LaunchConfiguration('odom_topic')
    cloud_topic = LaunchConfiguration('cloud_topic')
    frame_id = LaunchConfiguration('frame_id')
    depth_topic = LaunchConfiguration('depth_topic')
    map_size_x = LaunchConfiguration('map_size_x')
    map_size_y = LaunchConfiguration('map_size_y')
    map_size_z = LaunchConfiguration('map_size_z')
    obj_num_set = LaunchConfiguration('obj_num_set')
    max_vel = LaunchConfiguration('max_vel')
    max_acc = LaunchConfiguration('max_acc')
    planning_horizon = LaunchConfiguration('planning_horizon')

    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')

    declare = [
        DeclareLaunchArgument('odom_topic', default_value='/Odometry'),
        DeclareLaunchArgument('cloud_topic', default_value='/cloud_registered'),
        DeclareLaunchArgument('frame_id', default_value='camera_init'),
        DeclareLaunchArgument('depth_topic', default_value='/stereo/depth'),
        DeclareLaunchArgument('map_size_x', default_value='42.0'),
        DeclareLaunchArgument('map_size_y', default_value='30.0'),
        DeclareLaunchArgument('map_size_z', default_value='5.0'),

        DeclareLaunchArgument('obj_num_set', default_value='10'),
        DeclareLaunchArgument('max_vel', default_value='2.0'),
        DeclareLaunchArgument('max_acc', default_value='3.0'),
        DeclareLaunchArgument('planning_horizon', default_value='7.5'),

        DeclareLaunchArgument('use_rviz', default_value='true'),
        
    ]

    # -----------------------------
    # Static TFs
    # -----------------------------
    # 1) world -> map
    tf_world_map = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_world_map',
        output='screen',
        arguments=[
            '0', '0', '0',
            '0', '0', '0', '1',
            'world', 'map'
        ]
    )

    # 2) map -> camera_init
    tf_map_camera_init = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_map_camera_init',
        output='screen',
        arguments=[
            '0', '0', '0',
            '0', '0', '0', '1',
            'map', 'camera_init'
        ]
    )

    # 3) body -> base_link
    tf_body_base_link = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_body_base_link',
        output='screen',
        arguments=[
            '0', '0', '0',
            '0', '0', '0', '1',
            'body', 'base_link'
        ]
    )

    # -----------------------------
    # EGO Planner
    # -----------------------------
    ego = Node(
        package='ego_planner',
        executable='ego_planner_node',
        name='ego_planner_node',
        output='screen',
        remappings=[
            ('odom_world', odom_topic),
            ('grid_map/odom', odom_topic),
            ('grid_map/cloud', cloud_topic),
            
            ('grid_map/occupancy_inflate', '/grid_map/occupancy_inflate'),
            ('planning/bspline', '/planning/bspline'),
            ('planning/data_display', '/planning/data_display'),
            ('optimal_list', '/plan_vis/optimal_list'),
            ('goal_point', '/plan_vis/goal_point'),
            ('global_list', '/plan_vis/global_list'),
            ('init_list', '/plan_vis/init_list'),
            ('a_star_list', '/plan_vis/a_star_list'),

            # 如果你后面确认 goal 话题需要显式接入，再打开下面一行
            # ('goal', '/move_base_simple/goal'),
        ],
        parameters=[
            # FSM
            {'fsm/flight_type': 1},
            {'fsm/thresh_replan_time': 1.0},
            {'fsm/thresh_no_replan_meter': 1.0},
            {'fsm/planning_horizon': planning_horizon},
            {'fsm/planning_horizen_time': 3.0},
            {'fsm/emergency_time': 1.0},
            {'fsm/realworld_experiment': True},
            {'fsm/fail_safe': True},

            # Grid map
            {'grid_map/frame_id': frame_id},
            {'grid_map/pose_type': 1},

            {'grid_map/resolution': 0.1},
            {'grid_map/map_size_x': map_size_x},
            {'grid_map/map_size_y': map_size_y},
            {'grid_map/map_size_z': map_size_z},

            {'grid_map/local_update_range_x': 5.5},
            {'grid_map/local_update_range_y': 5.5},
            {'grid_map/local_update_range_z': 4.5},

            {'grid_map/obstacles_inflation': 0.099},
            {'grid_map/local_map_margin': 10},
            {'grid_map/ground_height': 0.05},

            # LiDAR-only
            {'grid_map/use_depth_filter': True},
            {'grid_map/depth_filter_tolerance': 0.15},
            {'grid_map/depth_filter_maxdist': 5.0},
            {'grid_map/depth_filter_mindist': 0.2},
            {'grid_map/depth_filter_margin': 2},
            {'grid_map/k_depth_scaling_factor': 1000.0},
            {'grid_map/skip_pixel': 2},

            # local fusion
            {'grid_map/p_hit': 0.65},
            {'grid_map/p_miss': 0.35},
            {'grid_map/p_min': 0.12},
            {'grid_map/p_max': 0.90},
            {'grid_map/p_occ': 0.80},

            {'grid_map/min_ray_length': 0.1},
            {'grid_map/max_ray_length': 4.5},

            {'grid_map/virtual_ceil_height': 2.9},
            {'grid_map/visualization_truncate_height': 1.8},
            {'grid_map/show_occ_time': False},

            # Planner manager
            {'manager/max_vel': max_vel},
            {'manager/max_acc': max_acc},
            {'manager/planning_horizon': planning_horizon},
            {'manager/max_jerk': 4.0},
            {'manager/control_points_distance': 0.4},
            {'manager/feasibility_tolerance': 0.05},
            {'manager/use_distinctive_trajs': False},
            {'manager/drone_id': 0},

            # B-spline limits
            {'bspline/limit_vel': max_vel},
            {'bspline/limit_acc': max_acc},
            {'bspline/limit_ratio': 1.1},

            # Optimization
            {'optimization/lambda_smooth': 1.0},
            {'optimization/lambda_collision': 0.5},
            {'optimization/lambda_feasibility': 0.1},
            {'optimization/lambda_fitness': 1.0},
            {'optimization/dist0': 0.5},
            {'optimization/swarm_clearance': 0.5},
            {'optimization/max_vel': max_vel},
            {'optimization/max_acc': max_acc},

            # Prediction
            {'prediction/obj_num': obj_num_set},
            {'prediction/lambda': 1.0},
            {'prediction/predict_rate': 1.0},
        ],
        arguments=[
            '--ros-args',
            '--log-level', 'ego_planner:=debug',
            '--log-level', 'rclcpp:=info'
        ],
    )

    

    traj_server_node = Node(
        package='ego_planner',
        executable='traj_server',
        name='traj_server',
        output='screen',

        remappings=[
            ('planning/bspline', '/planning/bspline'),
            ('position_cmd', '/planning/pos_cmd_raw'),
        ],

        parameters=[
            {'traj_server/time_forward': 1.0}
        ]
    )

    # pos_cmd_tf_node = Node(
    #     package='ego_planner',
    #     executable='pos_cmd_tf_node',
    #     name='pos_cmd_tf_node',
    #     output='screen',
    #     parameters=[
    #         {'input_topic': '/planning/pos_cmd_raw'},
    #         {'output_topic': '/planning/pos_cmd'},
    #         {'input_frame': 'camera_init'},
    #         {'output_frame': 'world'},
    #         {'use_incoming_frame_id': False},
    #         {'tf_timeout_sec': 0.1},
    #     ]
    # )

    ld = LaunchDescription()

    for a in declare:
        ld.add_action(a)

    ld.add_action(tf_world_map)
    ld.add_action(tf_map_camera_init)
    ld.add_action(tf_body_base_link)
    ld.add_action(ego)
    ld.add_action(traj_server_node)
    #ld.add_action(pos_cmd_tf_node)
    return ld
