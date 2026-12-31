#!/usr/bin/env python3
"""
Livox LiDAR Gazebo Garden 启动文件
用于启动迁移后的 Livox 仿真环境 (Gazebo Garden + ROS 2)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('livox_gazebo_garden')

    # 世界文件：相对本包 worlds 目录的文件名，或绝对路径（绝对路径时用 world_resource_path 提供资源目录）
    world_file_arg = DeclareLaunchArgument(
        'world_file', default_value='ego.sdf',
        description='world 文件名（相对本包 worlds 目录）或绝对路径')
    world_resource_path_arg = DeclareLaunchArgument(
        'world_resource_path', default_value='',
        description='额外加入 GZ_SIM_RESOURCE_PATH 的目录（世界文件所在目录）')

    world_file = LaunchConfiguration('world_file')
    world_path = PythonExpression([
        "'", world_file, "' if '", world_file, "'.startswith('/') else '", pkg_dir, "/worlds/' + '", world_file, "'"
    ])
    world_name = PythonExpression([
        "__import__('os').path.splitext(__import__('os').path.basename('", world_file, "'))[0]"
    ])

    # 将你的模型文件夹、世界文件夹都加入资源路径
# export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:/home/ywj/.gazebo/models:/home/ywj/dog_slam/LIO-SAM_MID360_ROS2_PKG/ros2/src/livox_gazebo_garden/worlds:/home/ywj/dog_slam/LIO-SAM_MID360_ROS2_PKG/ros2/src/livox_gazebo_garden/models

    env_vars = [
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH',
            f'{os.path.expanduser("~/.gazebo/models")}:'
            f'{pkg_dir}/worlds:'
            f'/usr/share/gz/gz-sim'),
        SetEnvironmentVariable('GAZEBO_RESOURCE_PATH',
            f'{pkg_dir}:'
            f'/usr/share/gz/gz-sim'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
            PythonExpression([
                f"'{pkg_dir}/worlds:{pkg_dir}:/usr/share/gz/gz-sim'",
                " + ((':' + '", LaunchConfiguration('world_resource_path'),
                "') if '", LaunchConfiguration('world_resource_path'), "' else '')"
            ])),
        SetEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH',
            f'{pkg_dir}/lib:'
            '/opt/ros/humble/lib:'
            '${GZ_SIM_SYSTEM_PLUGIN_PATH}'),
    ]

    # world_file = 'test_zone.world'
    # world_file = 'ego.sdf'   # 默认由 world_file 启动参数决定

    gazebo_process = ExecuteProcess(
        cmd=['taskset', '-c', '0,1,2,3', 'gz', 'sim', '-r', world_path],
        output='screen',
    )

    sdf_path = os.path.join(pkg_dir, 'urdf', 'my_robot', 'my_robot.sdf')
    urdf_path = os.path.join(pkg_dir, 'urdf', 'my_robot', 'my_robot.urdf')
    
    with open(urdf_path, 'r') as f:
        robot_desc = f.read()
    
    # robot_state_publisher = Node(
    #     package='robot_state_publisher',
    #     executable='robot_state_publisher',
    #     name='robot_state_publisher',
    #     parameters=[{
    #         'robot_description': robot_desc,
    #         'use_sim_time': True,
    #         'publish_frequency': 10.0,
    #     }],
    #     output='screen',
    # )

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_entity',
        arguments=[
            '-file', sdf_path,
            '-name', 'mid360_robot',
            '-world', world_name,
            '-x', '0.0', '-y', '0.0', '-z', '0.5',
            '-timeout', '60.0',
        ],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    bridge_config = os.path.join(pkg_dir, 'config', 'bridge.yaml')
    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge',
        parameters=[{'config_file': bridge_config}],
        output='screen',
        prefix=['taskset -c 0,1,2,3'],
    )

    # joint_state_publisher 已禁用以节省CPU
    # 如需关节状态可视化，取消注释以下代码
    # joint_state_publisher = Node(
    #     package='joint_state_publisher',
    #     executable='joint_state_publisher',
    #     name='joint_state_publisher',
    #     parameters=[{'use_sim_time': True, 'rate': 10.0}],
    #     output='screen',
    # )

    static_transform_livox_frame_to_mid360_robot_livox_frame_lidar = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_transform_livox_frame_to_mid360_robot_livox_frame_lidar',
        parameters=[{'use_sim_time': True}],
        arguments=['0.0', '0.0', '0.0', '0.0', '0.0', '0.0', 'livox_frame', 'mid360_robot/livox_frame/lidar'],
        output='screen'
    )

    rviz_config = os.path.join(pkg_dir, 'rviz', 'my_robot.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        output='screen',
        prefix=['taskset -c 0,1,2,3'],
    )

    # ---- 真值 odom 位姿桥（不跑 localization / LIO 的仿真导航）----
    # Gazebo DiffDrive odom 作为定位真值：
    #   odom -> base_footprint TF、map -> odom 恒等 TF、/pcl_pose（与 lidar_localization 同款）
    declare_args = [
        DeclareLaunchArgument('truth_pose', default_value='true',
                              description='是否启用 Gazebo odom 真值位姿桥（TF + /pcl_pose）'),
        DeclareLaunchArgument('odom_topic', default_value='/odom',
                              description='Gazebo 真值里程计话题（bridge 后的 ROS 话题）'),
        DeclareLaunchArgument('pose_topic', default_value='/pcl_pose',
                              description='输出位姿话题（在线由 lidar_localization 发布）'),
        DeclareLaunchArgument('map_frame', default_value='map'),
        DeclareLaunchArgument('odom_frame', default_value='odom'),
        DeclareLaunchArgument('base_frame', default_value='base_footprint'),
    ]

    truth_pose_condition = IfCondition(LaunchConfiguration('truth_pose'))

    odom_truth_bridge = Node(
        package='livox_gazebo_garden',
        executable='gazebo_odom_truth_bridge.py',
        name='gazebo_odom_truth_bridge',
        arguments=[
            '--odom-topic', LaunchConfiguration('odom_topic'),
            '--pose-topic', LaunchConfiguration('pose_topic'),
            '--map-frame', LaunchConfiguration('map_frame'),
            '--odom-frame', LaunchConfiguration('odom_frame'),
            '--base-frame', LaunchConfiguration('base_frame'),
            '--use-sim-time', 'true',
        ],
        output='screen',
        condition=truth_pose_condition,
    )

    # map 与 odom 原点对齐：无定位节点时用恒等 map->odom 顶替 lidar_localization 的 TF
    static_map_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_map_to_odom',
        parameters=[{'use_sim_time': True}],
        arguments=[
            '0.0', '0.0', '0.0', '0.0', '0.0', '0.0',
            LaunchConfiguration('map_frame'),
            LaunchConfiguration('odom_frame'),
        ],
        output='screen',
        condition=truth_pose_condition,
    )

    # SDF 中 livox_frame 相对 base_footprint_gazebo 的安装位姿 (0.14, 0, 1.05, rpy 0, 0.5236, 0)
    static_base_to_livox = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_base_to_livox',
        parameters=[{'use_sim_time': True}],
        arguments=[
            '0.14', '0.0', '1.05', '0.0', '0.5236', '0.0',
            LaunchConfiguration('base_frame'),
            'livox_frame',
        ],
        output='screen',
        condition=truth_pose_condition,
    )

    return LaunchDescription([
        world_file_arg,
        world_resource_path_arg,
        *declare_args,
        *env_vars,
        gazebo_process,
        # robot_state_publisher,
        TimerAction(period=15.0, actions=[spawn_entity]),
        static_transform_livox_frame_to_mid360_robot_livox_frame_lidar,
        static_map_to_odom,
        static_base_to_livox,
        odom_truth_bridge,
        TimerAction(period=20.0, actions=[
            bridge_node,
            # joint_state_publisher,  # 已禁用
            rviz_node,
        ]),
    ])
