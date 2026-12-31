import fractions
from tkinter import Frame
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction, IncludeLaunchDescription, ExecuteProcess
from launch.conditions import IfCondition
from launch_ros.actions import PushRosNamespace, Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression, TextSubstitution
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
from launch_ros.descriptions import ParameterFile
import os

# 导入nav2_common的RewrittenYaml
from nav2_common.launch import RewrittenYaml

# 导入全局配置
from ament_index_python.packages import get_package_share_directory
import sys, os

# 添加global_config包的路径到Python路径
try:
    global_config_path = get_package_share_directory('global_config')
    if global_config_path not in sys.path:
        sys.path.insert(0, global_config_path)
    from global_config import (
        MANUAL_BUILD_MAP, BUILD_TOOL, AUTO_BUILD_MAP, RECORD_ONLY, NAVIGATION_MODE, 
        ONLINE_LIDAR as ONLINE_LIDAR, 
        LIO_SAM_BASE_CODE_PATH as BASE_CODE_PATH, 
        DEFAULT_USE_SIM_TIME as DEFAULT_USE_SIM_TIME,
        DEFAULT_USE_SIM_TIME_STRING as DEFAULT_USE_SIM_TIME_STRING, 
        DEFAULT_BAG_PATH as DEFAULT_BAG_PATH,
        DEFAULT_RELIABILITY_OVERRIDE as DEFAULT_RELIABILITY_OVERRIDE, 
        LIO_SAM_DEFAULT_LOAM_SAVE_DIR as DEFAULT_LOAM_SAVE_DIR,
        NAV2_BASE_CODE_PATH, NAV2_DEFAULT_MAP_FILE, NAV2_DEFAULT_WEB_SCRIPT_PATH,
        NAV2_DEFAULT_BT_XML_PATH, NAV2_DEFAULT_PARAMS_FILE, NAV2_DEFAULT_PARAMS_3D_FILE,
        DEFAULT_USE_SIM_TIME_STRING, MAP_FRAME, ODOM_FRAME, 
        BASE_LINK_FRAME, LIVOX_FRAME, SLAM_ALGORITHM,
        SC_PGO_SAVE_DIRECTORY,DEFAULT_NAMESPACE,
        POINT_CLOUD_MAP_PATH, OCTOPLANNER_PARAMS_FILE,
    )
except Exception as e:
    print(f"导入global_config失败: {e}")
    # 如果导入失败，使用环境变量推导的默认值，避免绑定某台机器的 /home/<user>。
    dog_home = os.path.expanduser(os.environ.get('DOG_SLAM_HOME', '~/dog_slam'))
    dog_data = os.path.expanduser(os.environ.get('DOG_SLAM_DATA_HOME', '~'))
    dog_pkg = os.path.join(dog_home, 'LIO-SAM_MID360_ROS2_PKG')
    dog_src = os.path.join(dog_pkg, 'ros2', 'src')
    MANUAL_BUILD_MAP = False
    BUILD_TOOL = 'octomap_server'
    AUTO_BUILD_MAP = False
    RECORD_ONLY = False
    NAVIGATION_MODE = 'standalone'
    ONLINE_LIDAR = False
    BASE_CODE_PATH = os.path.join(dog_src, 'LIO-SAM_MID360_ROS2_DOG')
    DEFAULT_USE_SIM_TIME = True
    DEFAULT_USE_SIM_TIME_STRING = 'true'
    DEFAULT_BAG_PATH = os.path.join(dog_data, 'slam_data', 'livox_record_new')
    DEFAULT_RELIABILITY_OVERRIDE = os.path.join(dog_data, 'slam_data', 'reliability_override.yaml')
    DEFAULT_LOAM_SAVE_DIR = os.path.join(dog_data, 'slam_data', 'loam')
    NAV2_BASE_CODE_PATH = os.path.join(dog_src, 'nav2_dog_slam')
    NAV2_DEFAULT_MAP_FILE = os.path.join(dog_data, 'slam_data', 'grid_map', 'map.yaml')
    NAV2_DEFAULT_WEB_SCRIPT_PATH = os.path.join(NAV2_BASE_CODE_PATH, 'web', 'run_web.sh')
    NAV2_DEFAULT_BT_XML_PATH = '/opt/ros/humble/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml'
    NAV2_DEFAULT_PARAMS_FILE = os.path.join(NAV2_BASE_CODE_PATH, 'config', 'nav2_params.yaml')
    NAV2_DEFAULT_PARAMS_3D_FILE = os.path.join(NAV2_BASE_CODE_PATH, 'config', 'nav2_params_3d.yaml')
    MAP_FRAME = 'map'
    ODOM_FRAME = 'odom'
    BASE_LINK_FRAME = 'base_link' 
    LIVOX_FRAME = 'livox_frame'
    SLAM_ALGORITHM = 'super_lio'  # 默认算法
    SC_PGO_SAVE_DIRECTORY = os.path.join(dog_data, 'save_data')
    DEFAULT_NAMESPACE = ''
    POINT_CLOUD_MAP_PATH = os.path.join(dog_data, 'slam_data', '3d_map', '3dmap.pcd')
    OCTOPLANNER_PARAMS_FILE = os.path.join(dog_src, 'OctoPlanner3D-ROS2', 'config', 'params.yaml')

# 获取当前launch文件所在目录
current_dir = os.path.dirname(os.path.abspath(__file__))

# 定义不同LIO算法的话题映射配置
LIO_TOPIC_CONFIGS = {
    'fast_lio': {
        'pointcloud_topic': 'cloud_registered_body',
        'odom_topic': 'Odometry',
        'octomap_topic': 'cloud_registered',
        'target_frame': 'base_footprint',
        'map_frame': 'map'
    },
    'lio_sam': {
        'pointcloud_topic': 'lio_sam/mapping/cloud_registered_raw',
        'odom_topic': 'lio_sam/mapping/odometry',
        'octomap_topic': 'lio_sam/mapping/cloud_registered',
        'target_frame': 'base_footprint',
        'map_frame': 'map'
    },
    'point_lio': {
        'pointcloud_topic': 'cloud_registered_body',
        'odom_topic': 'Odometry',
        'octomap_topic': 'cloud_registeredy',
        'target_frame': 'base_footprint',
        'map_frame': 'map'
    },
    'super_lio': {
        'pointcloud_topic': 'lio/cloud_body_dense',
        'odom_topic': 'lio/odom',
        'octomap_topic': 'lio/cloud_world',
        'target_frame': 'base_footprint',
        'map_frame': 'map'
    },
    'super_lio_zg': {
        'pointcloud_topic': 'lio/cloud_body_dense',
        'odom_topic': 'lio/odom',
        'octomap_topic': 'lio/cloud_world',
        'target_frame': 'base_link',
        'map_frame': 'map'
    },
    'super_lio_gazebo': {
        'pointcloud_topic': 'livox/lidar',
        'odom_topic': 'lio/odom',
        'octomap_topic': 'livox/lidar',
        'target_frame': 'base_footprint',
        'map_frame': 'map'
    },
    # Gazebo 真值 odom：不跑 LIO、不跑 lidar_localization。
    # 位姿由 livox_gazebo_garden 的 gazebo_odom_truth_bridge 从 gz odom 发布：
    # map->odom 恒等、odom->base_footprint、/pcl_pose。
    'gazebo_gt': {
        'pointcloud_topic': 'livox/lidar',
        'odom_topic': 'odom',
        'octomap_topic': 'livox/lidar',
        'target_frame': 'base_footprint',
        'map_frame': 'map'
    },
    'no_lio': {
        'pointcloud_topic': 'lio/cloud_world',
        'odom_topic': 'lio/odom',
        'octomap_topic': 'lio/cloud_world',
        'target_frame': 'base_footprint',
        'map_frame': 'map'
    },
}


# 仿真（gazebo/gazebo_gt）默认使用 _sim 配置，避免改动实机 nav2_params_3d.yaml
NAV2_DEFAULT_PARAMS_3D_SIM_FILE = os.path.join(NAV2_BASE_CODE_PATH, 'config', 'nav2_params_3d_sim.yaml')
IS_SIM = str(SLAM_ALGORITHM).endswith('gazebo') or str(SLAM_ALGORITHM) == 'gazebo_gt'
NAV2_DEFAULT_PARAMS_3D_ACTIVE_FILE = (
    NAV2_DEFAULT_PARAMS_3D_SIM_FILE if IS_SIM else NAV2_DEFAULT_PARAMS_3D_FILE)

# 一键启动 Gazebo 仿真环境（sim:=true）时的默认资源；sim 默认 false，不影响实机运行
SIM_DEFAULT_WORLD_FILE = os.environ.get(
    'DOG_SLAM_SIM_WORLD_FILE',
    os.path.expanduser('~/git/xtd2_ws/XTDrone2_ego_planner/rkdrone_gz_sim/worlds/park_livo.sdf'))
SIM_DEFAULT_WORLD_RESOURCE_PATH = os.path.dirname(SIM_DEFAULT_WORLD_FILE)
SIM_DEFAULT_GRID_MAP_FILE = os.path.expanduser(os.environ.get(
    'DOG_SLAM_SIM_GRID_MAP_FILE', '~/slam_data/grid_map/park_livo/park_livo.yaml'))
SIM_DEFAULT_POINT_CLOUD_MAP = os.path.expanduser(os.environ.get(
    'DOG_SLAM_SIM_POINT_CLOUD_MAP', '~/slam_data/3d_map/park_livo_down10.pcd'))


def generate_launch_description():
    ns = LaunchConfiguration('ns', default=DEFAULT_NAMESPACE)
    
    # 定义 namespace 感知的 frame 变量
    # 当 ns 非空时，frame 加前缀；为空时保持原值
    ns_map_frame = PythonExpression(["'map' if '", ns, "' == '' else str('", ns, "/map')"])
    ns_odom_frame = PythonExpression(["'odom' if '", ns, "' == '' else str('", ns, "/odom')"])
    ns_base_footprint_frame = PythonExpression(["'base_footprint' if '", ns, "' == '' else str('", ns, "/base_footprint')"])
    ns_base_link_frame = PythonExpression(["'base_link' if '", ns, "' == '' else str('", ns, "/base_link')"])
    ns_aft_pgo_frame = PythonExpression(["'aft_pgo' if '", ns, "' == '' else str('", ns, "/aft_pgo')"])
    ns_scan_topic = PythonExpression(["'/scan' if '", ns, "' == '' else str('/", ns, "/scan')"])
    ns_map_topic = PythonExpression(["'/map' if '", ns, "' == '' else str('/", ns, "/map')"])
    nav_through_poses_bt_xml = os.path.join(
        NAV2_BASE_CODE_PATH, 'config',
        'navigate_through_poses_w_replanning_and_recovery_3d.xml')
    # OctoPlanner 话题（支持namespace）
    ns_planned_path_topic = PythonExpression(["'/planned_path' if '", ns, "' == '' else str('/", ns, "/planned_path')"])
    ns_test_path_topic = PythonExpression(["'/test_path' if '", ns, "' == '' else str('/", ns, "/test_path')"])
    
    # 定义启动参数
    use_sim_time = LaunchConfiguration('use_sim_time', default=DEFAULT_USE_SIM_TIME)
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value=str(DEFAULT_USE_SIM_TIME_STRING),
        description='Use simulation (Gazebo) clock')
    map_file = LaunchConfiguration('map_file')
    nav2_params_file = LaunchConfiguration('nav2_params_file')

    # 一键仿真：sim:=true 时同时拉起 Gazebo 世界 + 机器人 + gz_bridge + RViz + 真值 TF
    # （复用 livox_gazebo_garden/livox_garden.launch.py，内部已定时 spawn 与启动可视化）
    # 仿真需配合环境变量 SLAM_ALGORITHM=gazebo_gt 使用，例如：
    #   SLAM_ALGORITHM=gazebo_gt ros2 launch nav2_dog_slam lio_nav2_unified_3d.launch.py sim:=true
    sim = LaunchConfiguration('sim')
    declare_sim_cmd = DeclareLaunchArgument(
        'sim',
        default_value='false',
        description='为 true 时同时启动 Gazebo 仿真环境（世界/机器人/bridge/RViz）；实机保持 false')
    declare_world_file_cmd = DeclareLaunchArgument(
        'world_file',
        default_value=SIM_DEFAULT_WORLD_FILE,
        description='sim:=true 时使用的 Gazebo 世界文件（支持绝对路径）')
    declare_world_resource_path_cmd = DeclareLaunchArgument(
        'world_resource_path',
        default_value=SIM_DEFAULT_WORLD_RESOURCE_PATH,
        description='sim:=true 时的 Gazebo 资源目录')
    declare_sim_truth_pose_cmd = DeclareLaunchArgument(
        'sim_truth_pose',
        default_value='true',
        description='真实值位姿桥：odom->base_footprint、map->odom、/pcl_pose（仅仿真用）')
    map_3d_file = LaunchConfiguration('map_3d_file')
    declare_map_3d_file_cmd = DeclareLaunchArgument(
        'map_3d_file',
        default_value=PythonExpression([
            "'", SIM_DEFAULT_POINT_CLOUD_MAP, "' if '", sim, "' == 'true' else '", POINT_CLOUD_MAP_PATH, "'"]),
        description='3D 点云地图（OctoPlanner input_pcd），sim:=true 时默认用 park_livo 点云')

    sim_world_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('livox_gazebo_garden'), 'launch', 'livox_garden.launch.py')]),
        launch_arguments={
            'world_file': LaunchConfiguration('world_file'),
            'world_resource_path': LaunchConfiguration('world_resource_path'),
            'truth_pose': LaunchConfiguration('sim_truth_pose'),
        }.items(),
        condition=IfCondition(sim))
    
    # 定义launch目录路径
    bringup_dir = get_package_share_directory('nav2_dog_slam')
    launch_dir = os.path.join(bringup_dir, 'launch')

    declare_map_file_cmd = DeclareLaunchArgument(
        'map_file',
        default_value=PythonExpression([
            "'", SIM_DEFAULT_GRID_MAP_FILE, "' if '", sim, "' == 'true' else '", NAV2_DEFAULT_MAP_FILE, "'"]),
        description='Full path to map file to load')
    
    declare_nav2_params_file_cmd = DeclareLaunchArgument(
        'nav2_params_file',
        default_value=NAV2_DEFAULT_PARAMS_3D_ACTIVE_FILE,
        description='Full path to the Nav2 3D parameters file')

    # declare_localization_cmd = DeclareLaunchArgument(
    #     'localization',
    #     default_value='amcl',
    #     description='Localization backend to use: amcl or slam_toolbox'
    # )

    # 创建RewrittenYaml配置 - 支持namespace
    if ns == '':
        configured_params = nav2_params_file
    else:
        configured_params = ParameterFile(
            RewrittenYaml(
                source_file=nav2_params_file,
                root_key=ns,
                param_rewrites={
                    'global_frame_id': [ns, '/map'],
                    'odom_frame_id': [ns, '/odom'],
                    'base_frame_id': [ns, '/base_link'],
                    'map_frame': [ns, '/map'], 
                    'odom_frame': [ns, '/odom'],
                    'base_frame': [ns, '/base_link'],
                    'local_frame': [ns, '/odom'],
                    'global_frame': [ns, '/map'],
                    'topic': [ns, '/scan']
                },
                convert_types=True),
            allow_substs=True)
    
    # 根据SLAM_ALGORITHM参数选择启动不同的SLAM算法
    # 获取当前选择的LIO算法的话题配置
    lio_config = LIO_TOPIC_CONFIGS.get(SLAM_ALGORITHM, LIO_TOPIC_CONFIGS['super_lio'])
    lio_cloud_topic = lio_config['pointcloud_topic']
    ns_pointcloud_topic = PythonExpression([
        f"str('/{lio_cloud_topic}') if '", ns,
        f"' == '' else str('/", ns, f"/{lio_cloud_topic}')"
    ])
    
    # FAST-LIO
    fast_lio_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('fast_lio'), 'launch', 'mapping.launch.py')]),
        launch_arguments={
            'use_sim_time': use_sim_time
        }.items(),
        condition=IfCondition(PythonExpression(["'", SLAM_ALGORITHM, "' == 'fast_lio'"]))
    )
    
    # Point-LIO
    try:
        point_lio_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([os.path.join(
                get_package_share_directory('point_lio'), 'launch', 'mapping_mid360.launch.py')]),
            launch_arguments={
                'use_sim_time': use_sim_time
            }.items(),
            condition=IfCondition(PythonExpression(["'", SLAM_ALGORITHM, "' == 'point_lio'"]))
        )
    except Exception as e:
        print(f"Point-LIO package not found: {e}")
        # 创建一个空的动作作为占位符
        from launch.actions import LogInfo
        point_lio_launch = LogInfo(msg="Point-LIO package not found, skipping...")
    
    
    # LIO-SAM
    try:
        lio_sam_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([os.path.join(
                get_package_share_directory('lio_sam'), 'launch', 'lio_sam.launch.py')]),
            launch_arguments={
                'use_sim_time': use_sim_time
            }.items(),
            condition=IfCondition(PythonExpression(["'", SLAM_ALGORITHM, "' == 'lio_sam'"]))
        )
    except Exception as e:
        print(f"LIO-SAM package not found: {e}")
        # 创建一个空的动作作为占位符
        from launch.actions import LogInfo
        lio_sam_launch = LogInfo(msg="LIO-SAM package not found, skipping...")

    # Super-LIO
    try:
        super_lio_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([os.path.join(
                get_package_share_directory('super_lio'), 'launch', 'Livox_mid360.py')]),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'ns': ns
            }.items(),
            condition=IfCondition(PythonExpression(["'", SLAM_ALGORITHM, "' == 'super_lio'"]))
        )
    except Exception as e:
        print(f"Super-LIO package not found: {e}")
        from launch.actions import LogInfo
        super_lio_launch = LogInfo(msg="Super-LIO package not found, skipping...")
    
    # Super-LIO
    try:
        super_lio_zg_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([os.path.join(
                get_package_share_directory('super_lio'), 'launch', 'Livox_mid360_zg.py')]),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'ns': ns
            }.items(),
            condition=IfCondition(PythonExpression(["'", SLAM_ALGORITHM, "' == 'super_lio_zg'"]))
        )
    except Exception as e:
        print(f"Super-LIO package not found: {e}")
        from launch.actions import LogInfo
        super_lio_zg_launch = LogInfo(msg="Super-LIO package not found, skipping...")

    # Super-LIO
    try:
        super_lio_gazebo_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([os.path.join(
                get_package_share_directory('super_lio'), 'launch', 'gazebo_mid360.py')]),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'ns': ns
            }.items(),
            condition=IfCondition(PythonExpression(["'", SLAM_ALGORITHM, "' == 'super_lio_gazebo'"]))
        )
    except Exception as e:
        print(f"Super-LIO package not found: {e}")
        # 创建一个空的动作作为占位符
        from launch.actions import LogInfo
        super_lio_gazebo_launch = LogInfo(msg="Super-LIO package not found, skipping...")















    # ============================================
    # 第一步：定义所有可能的节点
    # ============================================
    
    # 统一的节点配置
    unified_nodes = []
    nav2_actions = []
    web_actions = []
    
    # 1. 基础节点（所有模式都需要）
    # 注意：dynamic_base_footprint发布功能已迁移到各LIO算法的C++部分，此处不再需要
    
    # PointCloud to LaserScan 节点
    if str(SLAM_ALGORITHM).endswith('gazebo') or str(SLAM_ALGORITHM) == 'gazebo_gt':
        min_height = 0.2
    else:
        min_height = -0.3

    pointcloud_to_laserscan_node = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        remappings=[
            ('cloud_in', lio_config['pointcloud_topic']),
            ('scan', 'scan'),
            ('/tf', '/tf'),
            ('/tf_static', '/tf_static')
        ],
        parameters=[{
            'transform_tolerance': 0.5,
            'min_height': min_height,
            'max_height': 1.0,
            'angle_min': -2.82,
            'angle_max': 2.82,
            'angle_increment': 0.0174532925166667,
            'scan_time': 0.1,
            'range_min': 0.1,
            'range_max': 100.0,
            'use_inf': True,
            'inf_epsilon': 1.0,
            'use_sim_time': use_sim_time,
            'target_frame': ns_base_footprint_frame,
            'concurrency_level': 1,
        }],
        output='screen',
        prefix=['taskset -c 5'],
        condition=IfCondition(PythonExpression(["'", SLAM_ALGORITHM, "' != 'no_lio'"]))
    )
    
    # rosbridge_websocket节点
    rosbridge_websocket = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        output='screen',
        parameters=[
            {'port': 9090},
            {'default_call_service_timeout': 5.0},
            {'call_services_in_new_thread': False},  # True→False，避免每次调用产生新线程，降低CPU
            {'send_action_goals_in_new_thread': False},  # True→False，避免每次目标产生新线程
            {'fragment_timeout': 120},          # 120s，匹配前端120s超时，6000x2000大图传输需30-50s
            {'max_message_size': 500000000},     # 500MB，支持超大OccupancyGrid地图
            {'unregister_timeout': 10.0},       # 订阅者注销超时，清理断开连接的积压
            {'publish_timeout': 2.0},           # 发布超时，超时丢弃不再占用内存
            {'retry_startup_delay': 5.0}       # 重连间隔
        ],
        prefix=['taskset -c 1,2,3'],
    )
    
    # web控制脚本
    web_script_process = ExecuteProcess(
        cmd=['taskset', '-c', '1,2,3', 'bash', NAV2_DEFAULT_WEB_SCRIPT_PATH],
        output='screen',
        shell=False
    )
    
    # 2. 建图工具节点
    # 合并后的slam_toolbox节点（支持建图和导航两种模式）
    # slam_toolbox_params = LaunchConfiguration('slam_toolbox_params')
    # declare_slam_toolbox_params_cmd = DeclareLaunchArgument(
    #     'slam_toolbox_params',
    #     default_value=NAV2_DEFAULT_PARAMS_FILE,
    #     description='Full path to slam_toolbox parameters file')
    
    # slam_toolbox_node = Node(
    #     package='slam_toolbox',
    #     executable='async_slam_toolbox_node',
    #     name='slam_toolbox_node',
    #     output='screen',
    #     parameters=[
    #         configured_params,
    #         {
    #             'use_sim_time': use_sim_time,
    #             'odom_frame': ns_odom_frame,
    #             'map_frame': ns_map_frame,
    #             'base_frame': ns_base_footprint_frame,
    #             'map_topic': ns_map_topic,
    #         }
    #     ],
    #     prefix=['taskset -c 5,6'],
    #     remappings=[
    #         ('/tf', '/tf'),
    #         ('/tf_static', '/tf_static'),
    #         ('initialpose', '/initialpose')
    #     ],
    #     respawn=True,
    #     respawn_delay=2.0
    # )
    
    # # octomap_server节点
    # octomap_server_node = Node(
    #     package='octomap_server',
    #     executable='octomap_server_node',
    #     name='octomap_server',
    #     output='screen',
    #     parameters=[{
    #         'frame_id': ns_map_frame,
    #         'sensor_model/max_range': 100.0,
    #         'sensor_model/min_range': 0.4,
    #         'sensor_model/insert_free_space': 'True',
    #         'resolution': 0.05,
    #         'occupancy_min_z': -0.1,
    #         'occupancy_max_z': 1.0,
    #         'publish_2d_map': 'True',
    #         'use_sim_time': use_sim_time,
    #     }],
    #     prefix=['taskset -c 4,5'],
    #     remappings=[
    #         ('cloud_in', lio_config['octomap_topic']),
    #         ('/tf', '/tf'),
    #         ('/tf_static', '/tf_static')
    #     ]
    # )
    
    # 3. 导航相关节点
    
    # map_server节点
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'yaml_filename': map_file},
            {'frame_id': ns_map_frame}
        ],
        prefix=['taskset -c 1,2,3'],
        remappings=[
            ('/tf', '/tf'),
            ('/tf_static', '/tf_static')
        ]
    )

    # amcl_node = Node(
    #     package='nav2_amcl',
    #     executable='amcl',
    #     name='amcl',
    #     output='screen',
    #     parameters=[
    #         configured_params,
    #         {
    #             'global_frame_id': ns_map_frame,
    #             'odom_frame_id': ns_odom_frame,
    #             'base_frame_id': ns_base_footprint_frame,
    #             'map_topic': ns_map_topic,
    #         }
    #     ],
    #     remappings=[
    #         ('/tf', '/tf'),
    #         ('/tf_static', '/tf_static'),
    #         ('initialpose', '/initialpose')
    #     ],
    #     prefix=['taskset -c 5,6']
    # )
    
    # # 生命周期管理器节点
    # lifecycle_manager_amcl = Node(
    #     package='nav2_lifecycle_manager',
    #     executable='lifecycle_manager',
    #     name='lifecycle_manager_amcl',
    #     output='screen',
    #     parameters=[{
    #         'use_sim_time': use_sim_time,
    #         'autostart': True,
    #         'node_names': ['amcl']
    #     }],
    #     prefix=['taskset -c 1,2,3'],
    # )

    lidar_localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('lidar_localization_ros2'),
            'launch',
            'lidar_localization_dog.launch.py'
        )]),
        launch_arguments={
            'rviz': 'false',
            'use_sim_time': use_sim_time,
            'cloud_topic': ns_pointcloud_topic,
            'odom_topic': lio_config['odom_topic'],
        }.items(),
        # gazebo_gt 直接用 Gazebo odom 真值（gazebo_odom_truth_bridge 提供 map->odom/odom->base 与 /pcl_pose），
        # 不启动激光定位节点
        condition=IfCondition(PythonExpression(["'", SLAM_ALGORITHM, "' != 'gazebo_gt'"]))
    )




    lifecycle_manager_map_server = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map_server',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': ['map_server']
        }],
        prefix=['taskset -c 1,2,3'],
    )
    
    # 4. GPS融合节点
    # GPS预处理节点 - 处理GPS数据质量问题
    gps_preprocessor_node = Node(
        package='nav2_dog_slam',
        executable='gps_preprocessor.py',
        name='gps_preprocessor',
        output='screen',
        parameters=[{
            'min_satellites': 4,
            'max_hdop': 2.0,
            'min_accuracy': 0.1,
            'status_threshold': 0
        }],
        prefix=['taskset -c 1,2,3'],
    )
    
    # NavSat Transform节点 - GPS坐标转换
    # navsat_transform_node = Node(
    #     package='robot_localization',
    #     executable='navsat_transform_node',
    #     name='navsat_transform_node',
    #     output='screen',
    #     parameters=[os.path.join(bringup_dir, 'config', 'navsat_transform.yaml')],
    #     remappings=[
    #         ('/imu/data', '/livox/imu'),  # IMU数据话题
    #         ('/gps/fix', '/fix'),  # 使用预处理后的GPS数据
    #         ('/odometry/gps', '/odometry/gps'),  # 转换后的GPS里程计
    #         ('/odometry/filtered', '/odometry/gps_fused')  # EKF融合后的里程计
    #     ]
    # )
    
    # # EKF滤波器节点 - 传感器融合
    # ekf_filter_node = Node(
    #     package='robot_localization',
    #     executable='ekf_node',
    #     name='ekf_filter_node',
    #     output='screen',
    #     parameters=[os.path.join(bringup_dir, 'config', 'gps_ekf.yaml')],
    #     remappings=[
    #         ('/odometry/filtered', '/odometry/gps_fused'),  # GPS融合后的里程计
    #         ('/tf', '/tf'),
    #         ('/tf_static', '/tf_static')
    #     ]
    # )
    
    # # GPS融合生命周期管理器
    # lifecycle_manager_gps = Node(
    #     package='nav2_lifecycle_manager',
    #     executable='lifecycle_manager',
    #     name='lifecycle_manager_gps',
    #     output='screen',
    #     parameters=[{
    #         'use_sim_time': use_sim_time,
    #         'autostart': True,
    #         # 'node_names': ['gps_preprocessor', 'navsat_transform_node', 'ekf_filter_node']
    #         'node_names': ['navsat_transform_node']
    #     }]
    # )

    # 5. 3D导航栈节点（不含planner_server，octo_planner_rviz_node 提供compute_path_to_pose action）
    navigation_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'navigation_launch_3d.py')),
        launch_arguments={
            'namespace': ns,
            'use_sim_time': use_sim_time,
            'autostart': 'True',
            'params_file': nav2_params_file,
            'use_composition': 'False',
            'use_respawn': 'False',
            'container_name': 'nav2_container',
            'log_level': 'info',
            'map_frame': ns_map_frame,
            'odom_frame': ns_odom_frame,
            'base_frame': ns_base_footprint_frame,
            'scan_topic': ns_scan_topic,
            'pointcloud_topic': ns_pointcloud_topic,
            'odom_topic': 'lio/robo/odom' if SLAM_ALGORITHM.startswith('super_lio') else lio_config['odom_topic'],
            'nav_through_poses_bt_xml': nav_through_poses_bt_xml,
            'map_topic': ns_map_topic,
        }.items()
    )

    # OctoPlanner3D节点（地图可视化 + test mode + ComputePathToPose action server）
    # bt_navigator 的 ComputePathToPose BT node 直连此节点的 action server，
    # planner_server 不再需要。
    octo_planner_node = Node(
        package="octo_planner3d",
        executable="octo_planner_rviz_node",
        name="octo_planner_rviz_node",
        output="screen",
        parameters=[
            OCTOPLANNER_PARAMS_FILE,
            {
                "input_pcd": map_3d_file,
                "frame_id": ns_map_frame,
                "robot_base_frame": ns_base_footprint_frame,
                "map_frame": ns_map_frame,
                "use_sim_time": use_sim_time,
            },
        ],
        remappings=[
            # OctoPlanner 通过 ComputePathToPose action 为 Nav2 提供路径，
            # 并直接发布到 /rkbot/plan 供 RViz 显示。
            ("initialpose", 'initialpose'),
            ("clicked_point", "/clicked_point"),
            ("test_path", ns_test_path_topic),
        ],
        prefix=['taskset -c 0,1,2,3,5,6'],
    )

    # 交互式三维定位坐标 marker -> lidar_localization_ros2 (/initialpose, PoseWithCovarianceStamped)
    # 在 RViz 中拖拽绿色箭头即可更新 lidar_localization 的定位坐标
    goal_pose_marker_localization = Node(
        package='nav2_dog_slam',
        executable='goal_pose_interactive_marker.py',
        name='goal_pose_marker_localization',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'frame_id': ns_map_frame,
            'output_topic': 'initialpose',
            'output_type': 'pose',
            'marker_name': 'goal_marker_localization',
            'initial_x': 0.0,
            'initial_y': 0.0,
            'initial_z': 1.0,
        }],
        condition=IfCondition(PythonExpression(["'", SLAM_ALGORITHM, "' != 'gazebo_gt'"]))
    )

    # 交互式三维目标点 marker -> /goal_pose (PoseStamped)
    # 链路：/goal_pose 由 bt_navigator 订阅并转为 NavigateToPose action，
    #       bt_navigator 再通过 ComputePathToPose action 调用 OctoPlanner3D 规划
    goal_pose_marker_octo_planner = Node(
        package='nav2_dog_slam',
        executable='goal_pose_interactive_marker.py',
        name='goal_pose_marker_octo_planner',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'frame_id': ns_map_frame,
            'output_topic': 'goal_pose',
            'output_type': 'pose_stamped',
            'marker_name': 'goal_marker_octo_planner',
            'initial_x': 2.0,
            'initial_y': 0.0,
            'initial_z': 1.0,
        }],
    )

    # SC-PGO参数文件（统一ROS2参数格式）
    sc_pgo_config_file = PathJoinSubstitution([
        get_package_share_directory('sc_pgo_ros2'), 'config', 'btc_config.yaml'
    ])

    sc_pgo_node = Node(
        package="sc_pgo_ros2",
        executable="alaserPGO",
        name="alaserPGO",
        output="screen",
        parameters=[sc_pgo_config_file, {'save_directory': SC_PGO_SAVE_DIRECTORY}],
        remappings=[
            ("aft_mapped_to_init", lio_config['odom_topic']),
            ("velodyne_cloud_registered_local", lio_config['pointcloud_topic']),
            ("cloud_for_scancontext", lio_config['pointcloud_topic']),
            ("gps/fix", "/gps/fix"),
            ("tf", "/tf"),
            ("tf_static", "/tf_static"),
        ],
        prefix=['taskset -c 5,6'],
    )
    









    # ============================================
    # 第二步：根据配置条件决定启动哪些节点
    # ============================================
    
    # 1. 基础节点（所有模式都需要）
    # unified_nodes.append(pointcloud_to_laserscan_node)
    
    # 2. Web相关节点（所有模式都需要）
    web_actions.append(web_script_process)
    web_actions.append(rosbridge_websocket)
    
    # # 3. 建图模式配置
    # if MANUAL_BUILD_MAP:
    #     if BUILD_TOOL == 'slam_toolbox':
    #         # 建图模式 + slam_toolbox
    #         # unified_nodes.append(declare_slam_toolbox_params_cmd)
    #         unified_nodes.append(
    #             TimerAction(
    #                 period=5.0,
    #                 actions=[slam_toolbox_node]
    #             )
    #         )

    #         # 自动保存地图脚本（每隔2分钟）
    #         auto_save_map_script = os.path.join(
    #             get_package_share_directory('nav2_dog_slam'),
    #             'scripts', 'auto_save_map.sh'
    #         )
    #         auto_save_map_process = ExecuteProcess(
    #             cmd=['bash', auto_save_map_script],
    #             name='auto_save_map',
    #             output='screen'
    #         )
    #         unified_nodes.append(
    #             TimerAction(
    #                 period=120.0,  # 延迟10秒启动，等待slam_toolbox初始化
    #                 actions=[auto_save_map_process]
    #             )
    #         )
        # 
        # else:
        #     # 建图模式：添加octomap server
        #     unified_nodes.append(
        #         TimerAction(
        #             period=15.0,
        #             actions=[octomap_server_node]
        #         )
        #     )

    if MANUAL_BUILD_MAP or AUTO_BUILD_MAP:
        # 建图模式 + SC-PGO
        unified_nodes.append(
            TimerAction(
                period=10.0,  # 延迟10秒启动SC-PGO，确保LIO算法已初始化
                actions=[sc_pgo_node]
            )
        )
    

        
    if not MANUAL_BUILD_MAP and not AUTO_BUILD_MAP:
        nav2_actions.append(
            TimerAction(
                period=1.0,
                actions=[map_server_node]
            )
        )
        nav2_actions.append(
            TimerAction(
                period=1.5,
                actions=[lifecycle_manager_map_server]
            )
        )
        nav2_actions.append(
            TimerAction(
                period=2.0,
                actions=[lidar_localization_launch]
            )
        )

        # OctoPlanner3D（地图可视化 + 测试模式）
        nav2_actions.append(
            TimerAction(
                period=2.5,
                actions=[octo_planner_node]
            )
        )

        # 导航栈（不含planner_server）
        nav2_actions.append(
            TimerAction(
                period=3.0,
                actions=[navigation_include]
            )
        )

        # 交互式三维 marker（定位坐标 + 目标点）
        nav2_actions.append(goal_pose_marker_localization)
        nav2_actions.append(goal_pose_marker_octo_planner)

    # 建图模式：不加载localization和planner
    
    # 创建延迟启动动作
    delayed_web_launch = TimerAction(
        period=5.0,  # 延迟5秒启动web控制脚本
        actions=web_actions
    )
    
    # if nav2_actions:
    delayed_nav2_launch = TimerAction(
        period=5.0,  # 延迟5秒启动Nav2，确保SLAM算法已初始化
        actions=nav2_actions
    )
    
    # 创建并返回完整的launch description
    # 注意: 启动参数声明必须在使用它们的操作之前
    launch_actions = [
        # declare_namespace_cmd,
        declare_use_sim_time_cmd,
        # 0. 一键仿真参数与仿真世界（放在 PushRosNamespace 之前，避免被命名空间影响）
        declare_sim_cmd,
        declare_world_file_cmd,
        declare_world_resource_path_cmd,
        declare_sim_truth_pose_cmd,
        declare_map_3d_file_cmd,
        sim_world_launch,
        PushRosNamespace(ns),
        # 1. 声明所有启动参数
        declare_map_file_cmd,
        # declare_localization_cmd,
        declare_nav2_params_file_cmd,
        # 2. 启动主要组件（根据SLAM_ALGORITHM参数选择）
        fast_lio_launch,
        point_lio_launch,
        lio_sam_launch,
        super_lio_launch,
        super_lio_zg_launch,
        super_lio_gazebo_launch,
        # 3. 添加统一的节点配置
        *unified_nodes
    ]
    
    # 3. 添加web_actions（固定都要启动）
    launch_actions.append(delayed_web_launch)
    
    # # 4. 根据模式添加nav2_actions
    # if MANUAL_BUILD_MAP:
    #     # 建图模式：不需要添加Nav2
    #     pass
    # elif 'delayed_nav2_launch' in locals():
    #     # 导航模式：添加nav2
    
    launch_actions.append(delayed_nav2_launch)
    
    # 5. 如果AUTO_BUILD_MAP为True，延迟启动explore_lite
    if AUTO_BUILD_MAP and not MANUAL_BUILD_MAP:
        explore_lite_package_dir = get_package_share_directory('explore_lite')
        explore_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([os.path.join(
                explore_lite_package_dir, 'launch', 'explore.launch.py')])
        )
        delayed_explore_launch = TimerAction(
            period=60.0,  # 延迟60秒启动explore_lite
            actions=[explore_launch]
        )
        launch_actions.append(delayed_explore_launch)
    
    return LaunchDescription(launch_actions)