#!/usr/bin/env python3
"""
将机器狗（livox_gazebo_garden）挂载到 XTDrone2/rkdrone_gz_sim 的 Gazebo Garden 世界中，
与无人机（默认 park_livo 世界里的 gz_x500_depth）共存。

用法（两种模式）：
1) 独立挂载模式（默认）：先在另一个终端启动无人机仿真
     ros2 launch rkdrone_launch ros2_single_vehicle_demo_launch.py world_name:=park_livo
   再启动本文件把机器狗加入同一个 gz 世界：
     ros2 launch livox_gazebo_garden livox_garden_rkdrone.launch.py
2) 一键模式：由本文件拉起 rkdrone 世界 + 无人机，延时后挂载机器狗：
     ros2 launch livox_gazebo_garden livox_garden_rkdrone.launch.py launch_rkdrone:=true

与独立仿真（livox_garden.launch.py）的差异：
- 不启动 gz sim（复用 rkdrone 的 gz 世界），不桥接 /clock（由 rkdrone 的桥提供）；
- 机器狗所有 gz 话题统一加 /<robot_name>/ 前缀（默认 /dog/），避免与无人机的
  /livox/lidar、/livox/imu 冲突（无人机 obstacle_distance_publisher 与 ego_planner 依赖它们）；
- 运行时从 my_robot.sdf 派生带命名空间的临时 SDF，并把 package:// 网格 URI 改写为
  安装目录绝对路径，便于 rkdrone 启动的 gz server 解析网格。
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _write_namespaced_sdf(pkg_dir, robot_name):
    """从 my_robot.sdf 派生机器狗 SDF：模型名/话题/TF 帧加命名空间，网格改绝对路径。"""
    src = os.path.join(pkg_dir, 'urdf', 'my_robot', 'my_robot.sdf')
    with open(src, 'r') as f:
        sdf = f.read()

    ns = f'/{robot_name}'
    replacements = [
        ("<model name='car'>", f"<model name='{robot_name}'>"),
        ("<topic>livox/lidar</topic>", f"<topic>{ns}/livox/lidar</topic>"),
        ("<topic>livox/imu</topic>", f"<topic>{ns}/livox/imu</topic>"),
        ("<topic>front_lidar</topic>", f"<topic>{ns}/front_lidar</topic>"),
        ("<topic>front_lidar/imu</topic>", f"<topic>{ns}/front_lidar/imu</topic>"),
        ("<topic>rear_lidar</topic>", f"<topic>{ns}/rear_lidar</topic>"),
        ("<topic>rear_lidar/imu</topic>", f"<topic>{ns}/rear_lidar/imu</topic>"),
        ("<topic>/cmd_vel</topic>", f"<topic>{ns}/cmd_vel</topic>"),
        ("<odom_topic>/odom</odom_topic>", f"<odom_topic>{ns}/odom</odom_topic>"),
        ("<tf_topic>/tf</tf_topic>", f"<tf_topic>{ns}/tf</tf_topic>"),
        ("<frame_id>odom</frame_id>", f"<frame_id>{robot_name}/odom</frame_id>"),
        ("<child_frame_id>base_footprint_gazebo</child_frame_id>",
         f"<child_frame_id>{robot_name}/base_footprint_gazebo</child_frame_id>"),
        ("package://livox_gazebo_garden/meshes/", f"{pkg_dir}/meshes/"),
    ]
    for old, new in replacements:
        if old not in sdf:
            raise RuntimeError(f'my_robot.sdf 中缺少预期片段，无法生成命名空间模型: {old}')
        sdf = sdf.replace(old, new)

    out_path = os.path.join(tempfile.gettempdir(), f'{robot_name}_rkdrone.sdf')
    with open(out_path, 'w') as f:
        f.write(sdf)
    return out_path


def _spawn_dog(context):
    robot_name = LaunchConfiguration('robot_name').perform(context)
    world = LaunchConfiguration('world').perform(context)
    pkg_dir = get_package_share_directory('livox_gazebo_garden')
    sdf_path = _write_namespaced_sdf(pkg_dir, robot_name)
    return [
        Node(
            package='ros_gz_sim',
            executable='create',
            name=f'spawn_{robot_name}',
            arguments=[
                '-world', world,
                '-file', sdf_path,
                '-name', robot_name,
                '-x', LaunchConfiguration('x').perform(context),
                '-y', LaunchConfiguration('y').perform(context),
                '-z', LaunchConfiguration('z').perform(context),
                '-Y', LaunchConfiguration('yaw').perform(context),
            ],
            parameters=[{'use_sim_time': True}],
            output='screen',
        )
    ]


def generate_launch_description():
    pkg_dir = get_package_share_directory('livox_gazebo_garden')
    bridge_config = os.path.join(pkg_dir, 'config', 'bridge_rkdrone.yaml')

    # park_livo 原点地面垫片顶面 z=-0.288，无人机生成在原点 (0,0)；
    # 机器狗默认放在 (0.7, 0) 的垫片上，轮底距模型原点 0.005m -> z=-0.28
    declare_args = [
        DeclareLaunchArgument('world', default_value='park_livo',
                              description='rkdrone_gz_sim 中的世界名（不含 .sdf）'),
        DeclareLaunchArgument('robot_name', default_value='dog',
                              description='机器狗模型名 / 话题命名空间（/dog/...）'),
        DeclareLaunchArgument('x', default_value='0.7'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='-0.28'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='是否启动 rviz2'),
        DeclareLaunchArgument('launch_rkdrone', default_value='false',
                              description='true 时一并启动 rkdrone 世界与无人机'),
        DeclareLaunchArgument('truth_pose', default_value='true',
                              description='是否启用 Gazebo odom 真值位姿桥（TF + /pcl_pose）'),
        DeclareLaunchArgument('odom_topic', default_value='',
                              description='Gazebo 真值里程计话题，留空自动用 /<robot_name>/odom'),
    ]

    # WSL2 mirrored 网络下 gz-transport 必须固定回环，否则 spawn/bridge 客户端报 Host unreachable
    env_vars = [
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
    ]

    rkdrone_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('rkdrone_launch'), 'launch',
            'ros2_single_vehicle_demo_launch.py')),
        launch_arguments={'world_name': LaunchConfiguration('world')}.items(),
        condition=IfCondition(LaunchConfiguration('launch_rkdrone')),
    )

    spawn_attach = TimerAction(
        period=3.0,
        actions=[OpaqueFunction(function=_spawn_dog)],
        condition=UnlessCondition(LaunchConfiguration('launch_rkdrone')),
    )
    # rkdrone 启动链约 15s 后才生成无人机，机器狗在其后挂载
    spawn_with_rkdrone = TimerAction(
        period=20.0,
        actions=[OpaqueFunction(function=_spawn_dog)],
        condition=IfCondition(LaunchConfiguration('launch_rkdrone')),
    )

    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='dog_gz_bridge',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
        output='screen',
    )

    # gz 点云 frame_id 为 <model>/<link>/<sensor>，模型名取 robot_name
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='dog_livox_frame_to_gz_lidar',
        parameters=[{'use_sim_time': True}],
        arguments=[
            '0.0', '0.0', '0.0', '0.0', '0.0', '0.0',
            PythonExpression(["'", LaunchConfiguration('robot_name'), "/livox_frame'"]),
            PythonExpression(["'", LaunchConfiguration('robot_name'), "/livox_frame/lidar'"]),
        ],
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(pkg_dir, 'rviz', 'my_robot.rviz')],
        parameters=[{'use_sim_time': True}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    # ---- 真值 odom 位姿桥（与独立仿真同一脚本；帧/话题按 robot_name 加前缀）----
    # 机器狗在 /<robot_name>/ 命名空间下跑 3D 导航时：
    #   <robot_name>/odom -> <robot_name>/base_footprint TF、<robot_name>/map -> <robot_name>/odom 恒等 TF、
    #   /pcl_pose（task_dispatcher 机器狗分支订阅的绝对话题）+ /<robot_name>/pcl_pose（ns 下 web 用）
    truth_pose_condition = IfCondition(LaunchConfiguration('truth_pose'))
    robot_name_expr = LaunchConfiguration('robot_name')
    dog_odom_topic = PythonExpression([
        "'", LaunchConfiguration('odom_topic'), "' or '/", robot_name_expr, "/odom'"
    ])

    odom_truth_bridge = Node(
        package='livox_gazebo_garden',
        executable='gazebo_odom_truth_bridge.py',
        name='dog_gazebo_odom_truth_bridge',
        arguments=[
            '--odom-topic', dog_odom_topic,
            '--pose-topic', '/pcl_pose',
            '--pose-topic', PythonExpression(["'/", robot_name_expr, "/pcl_pose'"]),
            '--map-frame', PythonExpression(["'", robot_name_expr, "/map'"]),
            '--odom-frame', PythonExpression(["'", robot_name_expr, "/odom'"]),
            '--base-frame', PythonExpression(["'", robot_name_expr, "/base_footprint'"]),
            '--use-sim-time', 'true',
        ],
        output='screen',
        condition=truth_pose_condition,
    )

    static_map_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='dog_static_map_to_odom',
        parameters=[{'use_sim_time': True}],
        arguments=[
            '0.0', '0.0', '0.0', '0.0', '0.0', '0.0',
            PythonExpression(["'", robot_name_expr, "/map'"]),
            PythonExpression(["'", robot_name_expr, "/odom'"]),
        ],
        output='screen',
        condition=truth_pose_condition,
    )

    # SDF 中 livox_frame 相对 base_footprint_gazebo 的安装位姿 (0.07, 0, 0.38, rpy 0, 0.5236, 0)
    static_base_to_livox = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='dog_static_base_to_livox',
        parameters=[{'use_sim_time': True}],
        arguments=[
            '0.07', '0.0', '0.38', '0.0', '0.5236', '0.0',
            PythonExpression(["'", robot_name_expr, "/base_footprint'"]),
            PythonExpression(["'", robot_name_expr, "/livox_frame'"]),
        ],
        output='screen',
        condition=truth_pose_condition,
    )

    return LaunchDescription([
        *declare_args,
        *env_vars,
        rkdrone_launch,
        spawn_attach,
        spawn_with_rkdrone,
        bridge_node,
        static_tf,
        static_map_to_odom,
        static_base_to_livox,
        odom_truth_bridge,
        rviz_node,
    ])
