# 全局配置参数包
# 此文件作为标准Python模块，可以被其他模块导入使用
import os
import platform

# 获取当前主机名
current_machine = platform.node()
if ('RK3588' in current_machine) and ( ('zenoh' in os.environ.get('RMW_IMPLEMENTATION', '')) or ('24' in os.environ.get('ROS_DOMAIN_ID', '')) ) :
    current_machine = 'RK3588ZG'
    
# ========== LIO-SAM 相关配置 ==========
# 雷达倾斜配置开关
USE_TILT_CONFIG = False  # True: 使用倾斜配置文件, False: 使用默认配置文件

# 建图模式开关 - 支持从环境变量读取，如果未设置则使用默认值
MANUAL_BUILD_MAP = os.environ.get('MANUAL_BUILD_MAP', 'False').lower() == 'true'  # True: 建图模式（打开octomap server，不运行nav2和web）, False: 导航模式

# 建图工具选择
BUILD_TOOL = os.environ.get('BUILD_TOOL', 'octomap_server').lower()  # 建图模式工具选择

# SLAM算法选择
SLAM_ALGORITHM = os.environ.get('SLAM_ALGORITHM', 'fast_lio').lower()  # SLAM算法选择: fast_lio, point_lio, lio_sam, super_lio

# 自动建图模式开关 - 支持从环境变量读取，如果未设置则使用默认值
AUTO_BUILD_MAP = os.environ.get('AUTO_BUILD_MAP', 'False').lower() == 'true'  # True: 自动建图模式（延迟启动explore_lite）, False: 正常模式

# 仅记录模式开关
RECORD_ONLY = False  # True: 仅记录数据，不建图（不运行nav2和web）, False: 导航模式

# ========== Nav2 相关配置 ==========
# 导航模式配置
NAVIGATION_MODE = os.environ.get('NAVIGATION_MODE', 'standalone').lower()  # standalone: 独立模式, integrated: 集成模式

# ========== 路径根目录 ==========
# 保留主机 profile 和自动更新 YAML 的机制，仅将历史固定 home 前缀统一映射到环境变量。
# DOG_SLAM_GIT_HOME 用于旧 profile 中的 /home/<user>/git/dog_slam 布局；未单独设置时回退到 DOG_SLAM_HOME。
DOG_SLAM_HOME = os.path.expandvars(os.path.expanduser(
    os.environ.get('DOG_SLAM_HOME', '~/dog_slam')))
DOG_SLAM_GIT_HOME = os.path.expandvars(os.path.expanduser(
    os.environ.get('DOG_SLAM_GIT_HOME', DOG_SLAM_HOME)))
DOG_SLAM_DATA_HOME = os.path.expandvars(os.path.expanduser(
    os.environ.get('DOG_SLAM_DATA_HOME', '~')))

# 让 profile 中的 ${DOG_SLAM_*} 占位符可由 expandvars 展开，也传递给子进程。
os.environ.setdefault('DOG_SLAM_HOME', DOG_SLAM_HOME)
os.environ.setdefault('DOG_SLAM_GIT_HOME', DOG_SLAM_GIT_HOME)
os.environ.setdefault('DOG_SLAM_DATA_HOME', DOG_SLAM_DATA_HOME)

# ========== 主机特定的配置字典 ==========
config_by_machine = {
    'RK3588': {
        # RK3588主机配置 - 全局配置
        'DEFAULT_NAMESPACE': 'rkbot',
        'DEFAULT_USE_SIM_TIME': False,
        'ONLINE_LIDAR': True,

        # RK3588主机配置 - LIO-SAM
        'LIO_SAM_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/LIO-SAM_MID360_ROS2_DOG/',
        'DEFAULT_BAG_PATH': '${DOG_SLAM_DATA_HOME}/slam_data/livox_record_tilt_test_crop/',
        'DEFAULT_RELIABILITY_OVERRIDE': '${DOG_SLAM_DATA_HOME}/slam_data/reliability_override.yaml',
        'LIO_SAM_DEFAULT_LOAM_SAVE_DIR': '${DOG_SLAM_DATA_HOME}/slam_data/loam/',
        
        # RK3588主机配置 - Nav2
        'NAV2_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/',
        'NAV2_DEFAULT_MAP_FILE': "${DOG_SLAM_DATA_HOME}/slam_data/grid_map/map.yaml",
        'NAV2_DEFAULT_WEB_SCRIPT_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/web/run_web.sh',
        'NAV2_DEFAULT_BT_XML_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/navigate_to_pose_w_replanning_and_recovery.xml',
        'NAV2_DEFAULT_BT_XML_3D_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/navigate_to_pose_w_replanning_and_recovery_3d.xml',
        'NAV2_DEFAULT_PARAMS_FILE': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/nav2_params.yaml',
        'NAV2_DEFAULT_PARAMS_3D_FILE': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/nav2_params_3d.yaml',
        
        # RK3588主机配置 - FAST-LIO
        'FAST_LIO_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/FAST_LIO_ROS2_edit/',
        'FAST_LIO_LIDAR_TYPE': 1,  # 其他主机lidar_type为1
        'FAST_LIO_MAP_FILE_PATH': '${DOG_SLAM_DATA_HOME}/slam_data/pcd/test.pcd',  # 添加的地图文件路径
        
        # RK3588主机配置 - Livox MID360
        'LIVOX_MID360_CONFIG': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/livox_ros_driver2/config/MID360_config_smalldog.json',
        
        # RK3588主机配置 - Super-LIO
        'SUPER_LIO_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/Super-LIO/',
        'SUPER_LIO_SAVE_MAP': False,  # 在线机器人需要保存地图
        'SUPER_LIO_SAVE_MAP_DIR': '${DOG_SLAM_DATA_HOME}/slam_data/pcd',
        'SUPER_LIO_LIDAR_X': -0.15,  # 雷达x轴偏移量
        'SUPER_LIO_LIDAR_Z': -0.1,  # 雷达z轴偏移量
        'SUPER_LIO_LIDAR_TILT_ANGLE': -30.0,  # 雷达倾斜角度

        #SC-PGO
        'SC_PGO_SAVE_DIRECTORY': '${DOG_SLAM_DATA_HOME}/save_data/',
        
        # RK3588主机配置 - OctoPlanner3D
        'OCTOPLANNER_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/OctoPlanner3D-ROS2/',
        'OCTOPLANNER_PARAMS_FILE': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/OctoPlanner3D-ROS2/config/params.yaml',
        
        # RK3588主机配置 - 地图文件
        # 'NAV2_DEFAULT_MAP_FILE': "${DOG_SLAM_DATA_HOME}/slam_data/grid_map/map.yaml",
        # 'POINT_CLOUD_MAP_PATH': '${DOG_SLAM_DATA_HOME}/slam_data/3d_map/1f_down10.pcd',

        'NAV2_DEFAULT_MAP_FILE': "${DOG_SLAM_DATA_HOME}/slam_data/grid_map/map_10f.yaml",
        'POINT_CLOUD_MAP_PATH': '${DOG_SLAM_DATA_HOME}/slam_data/3d_map/10f_down9.pcd',
    },
    'RK3588ZG': {
        # RK3588主机配置 - 全局配置
        'DEFAULT_NAMESPACE': 'rkbot',
        'DEFAULT_USE_SIM_TIME': False,
        'ONLINE_LIDAR': True,
        
        # RK3588主机配置 - LIO-SAM
        'LIO_SAM_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/LIO-SAM_MID360_ROS2_DOG/',
        'DEFAULT_BAG_PATH': '${DOG_SLAM_DATA_HOME}/slam_data/livox_record_tilt_test_crop/',
        'DEFAULT_RELIABILITY_OVERRIDE': '${DOG_SLAM_DATA_HOME}/slam_data/reliability_override.yaml',
        'LIO_SAM_DEFAULT_LOAM_SAVE_DIR': '${DOG_SLAM_DATA_HOME}/slam_data/loam/',
        
        # RK3588ZG主机配置 - Nav2
        'NAV2_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/',
        'NAV2_DEFAULT_WEB_SCRIPT_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/web/run_web.sh',
        'NAV2_DEFAULT_BT_XML_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/navigate_to_pose_w_replanning_and_recovery.xml',
        'NAV2_DEFAULT_BT_XML_3D_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/navigate_to_pose_w_replanning_and_recovery_3d.xml',
        'NAV2_DEFAULT_PARAMS_FILE': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/nav2_params_zg_3d_airy.yaml',
        'NAV2_DEFAULT_PARAMS_3D_FILE': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/nav2_params_zg_3d_airy.yaml',
        # 'NAV2_DEFAULT_PARAMS_FILE': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/nav2_params_zg_2d_livox.yaml',
        
        # RK3588主机配置 - FAST-LIO
        'FAST_LIO_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/FAST_LIO_ROS2_edit/',
        'FAST_LIO_LIDAR_TYPE': 1,  # 其他主机lidar_type为1
        'FAST_LIO_MAP_FILE_PATH': '${DOG_SLAM_DATA_HOME}/slam_data/pcd/test.pcd',  # 添加的地图文件路径
        
        # RK3588主机配置 - Livox MID360
        'LIVOX_MID360_CONFIG': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/livox_ros_driver2/config/MID360_config_zg.json',
        
        # RK3588主机配置 - Super-LIO
        'SUPER_LIO_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/Super-LIO/',
        'SUPER_LIO_SAVE_MAP': True,  # 在线机器人需要保存地图
        'SUPER_LIO_SAVE_MAP_DIR': '${DOG_SLAM_DATA_HOME}/slam_data/pcd',
        'SUPER_LIO_LIDAR_X': -0.0,  # 雷达x轴偏移量
        'SUPER_LIO_LIDAR_Z': -0.0,  # 雷达z轴偏移量
        'SUPER_LIO_LIDAR_TILT_ANGLE': -11.0,  # 雷达倾斜角度

        #SC-PGO
        'SC_PGO_SAVE_DIRECTORY': '${DOG_SLAM_DATA_HOME}/save_data/',
        
        # RK3588ZG主机配置 - OctoPlanner3D
        'OCTOPLANNER_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/OctoPlanner3D-ROS2/',
        'OCTOPLANNER_PARAMS_FILE': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/OctoPlanner3D-ROS2/config/params.yaml',
        
        # RK3588ZG主机配置 - 地图文件
        'NAV2_DEFAULT_MAP_FILE': "${DOG_SLAM_DATA_HOME}/slam_data/grid_map/map.yaml",
        'POINT_CLOUD_MAP_PATH': '${DOG_SLAM_DATA_HOME}/slam_data/3d_map/3dmap.pcd',
    },
    'DESKTOP-4LS1SSN': {
        # DESKTOP-4LS1SSN主机配置 - 全局配置
        'DEFAULT_NAMESPACE': '',
        'DEFAULT_USE_SIM_TIME': True,
        'ONLINE_LIDAR': False,
        
        # DESKTOP-4LS1SSN主机配置 - LIO-SAM
        'LIO_SAM_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/LIO-SAM_MID360_ROS2_DOG/',
        'DEFAULT_BAG_PATH': '/mnt/d/projects/robot/livox_record_tilt_test2/',
        'DEFAULT_RELIABILITY_OVERRIDE': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/scripts/reliability_override.yaml',
        'LIO_SAM_DEFAULT_LOAM_SAVE_DIR': '/mnt/d/projects/LOAM/',
        
        # DESKTOP-4LS1SSN主机配置 - Nav2
        'NAV2_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/',
        'NAV2_DEFAULT_MAP_FILE': "${DOG_SLAM_DATA_HOME}/slam_data/grid_map/map.yaml",
        'NAV2_DEFAULT_WEB_SCRIPT_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/web/run_web.sh',
        'NAV2_DEFAULT_BT_XML_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/navigate_to_pose_w_replanning_and_recovery.xml',
        'NAV2_DEFAULT_BT_XML_3D_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/navigate_to_pose_w_replanning_and_recovery_3d.xml',
        'NAV2_DEFAULT_PARAMS_FILE': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/nav2_params_sim.yaml',
        'NAV2_DEFAULT_PARAMS_3D_FILE': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/nav2_params_3d.yaml',
        
        # DESKTOP-4LS1SSN主机配置 - FAST-LIO
        'FAST_LIO_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/FAST_LIO_ROS2_edit/',
        'FAST_LIO_LIDAR_TYPE': 5,  # DESKTOP-4LS1SSN主机lidar_type为5
        'FAST_LIO_MAP_FILE_PATH': '${DOG_SLAM_DATA_HOME}/pcd/test.pcd',  # 添加的地图文件路径
        
        # DESKTOP-4LS1SSN主机配置 - Livox MID360
        'LIVOX_MID360_CONFIG': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/livox_ros_driver2/config/MID360_config_gazebo.json',
        
        # DESKTOP-4LS1SSN主机配置 - Super-LIO
        'SUPER_LIO_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/Super-LIO/',
        'SUPER_LIO_SAVE_MAP': False,  # 离线开发可能需要保存地图
        'SUPER_LIO_SAVE_MAP_DIR': '${DOG_SLAM_DATA_HOME}/slam_data/pcd',
        'SUPER_LIO_LIDAR_X': -0.07,  # 雷达x轴偏移量
        'SUPER_LIO_LIDAR_Z': -0.1,  # 雷达z轴偏移量
        'SUPER_LIO_LIDAR_TILT_ANGLE': -0.0,  # 雷达倾斜角度
        
        #SC-PGO
        'SC_PGO_SAVE_DIRECTORY': '${DOG_SLAM_DATA_HOME}/save_data/',
        
        # DESKTOP-4LS1SSN主机配置 - OctoPlanner3D
        'OCTOPLANNER_BASE_CODE_PATH': '${DOG_SLAM_GIT_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/OctoPlanner3D-ROS2/',
        'OCTOPLANNER_PARAMS_FILE': '${DOG_SLAM_GIT_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/OctoPlanner3D-ROS2/config/params.yaml',
        
        # DESKTOP-4LS1SSN主机配置 - 地图文件
        'NAV2_DEFAULT_MAP_FILE': "${DOG_SLAM_DATA_HOME}/slam_data/grid_map/map.yaml",
        'POINT_CLOUD_MAP_PATH': '${DOG_SLAM_DATA_HOME}/slam_data/3d_map/3dmap.pcd',
    },
    'DESKTOP-ypat': {
        # DESKTOP-ypat主机配置 - 全局配置
        'DEFAULT_NAMESPACE': '',
        'DEFAULT_USE_SIM_TIME': True,
        'ONLINE_LIDAR': False,
        
        # DESKTOP-ypat主机配置 - LIO-SAM
        'LIO_SAM_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/LIO-SAM_MID360_ROS2_DOG/',
        'DEFAULT_BAG_PATH': '/mnt/d/work/robot/livox_record_tilt_test2/',
        'DEFAULT_RELIABILITY_OVERRIDE': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/scripts/reliability_override.yaml',
        'LIO_SAM_DEFAULT_LOAM_SAVE_DIR': '/mnt/d/work/LOAM/',
        
        # DESKTOP-ypat主机配置 - Nav2
        'NAV2_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/',
        'NAV2_DEFAULT_MAP_FILE': "${DOG_SLAM_DATA_HOME}/slam_data/grid_map/map.yaml",
        'NAV2_DEFAULT_WEB_SCRIPT_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/web/run_web.sh',
        'NAV2_DEFAULT_BT_XML_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/navigate_to_pose_w_replanning_and_recovery.xml',
        'NAV2_DEFAULT_BT_XML_3D_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/navigate_to_pose_w_replanning_and_recovery_3d.xml',
        'NAV2_DEFAULT_PARAMS_FILE': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/nav2_params_3d.yaml',
        'NAV2_DEFAULT_PARAMS_3D_FILE': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/nav2_params_3d.yaml',
        # 'NAV2_DEFAULT_PARAMS_FILE': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/nav2_params_zg_3d.yaml',
        
        # DESKTOP-ypat主机配置 - FAST-LIO
        'FAST_LIO_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/FAST_LIO_ROS2_edit/',
        'FAST_LIO_LIDAR_TYPE': 5,  # 其他主机lidar_type为5
        'FAST_LIO_MAP_FILE_PATH': '${DOG_SLAM_DATA_HOME}/pcd/test.pcd',  # 添加的地图文件路径
        
        # DESKTOP-ypat主机配置 - Livox MID360
        'LIVOX_MID360_CONFIG': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/livox_ros_driver2/config/MID360_config_gazebo.json',
        
        # DESKTOP-ypat主机配置 - Super-LIO
        'SUPER_LIO_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/Super-LIO/',
        'SUPER_LIO_SAVE_MAP': True,  # 离线开发可能需要保存地图
        'SUPER_LIO_SAVE_MAP_DIR': '${DOG_SLAM_DATA_HOME}/slam_data/pcd',
        'SUPER_LIO_LIDAR_X': -0.15,  # 雷达x轴偏移量
        'SUPER_LIO_LIDAR_Z': -0.1,  # 雷达z轴偏移量
        'SUPER_LIO_LIDAR_TILT_ANGLE': -30.0,  # 雷达倾斜角度
        
        #SC-PGO
        'SC_PGO_SAVE_DIRECTORY': '${DOG_SLAM_DATA_HOME}/save_data/',
        
        # DESKTOP-ypat主机配置 - OctoPlanner3D
        'OCTOPLANNER_BASE_CODE_PATH': '${DOG_SLAM_GIT_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/OctoPlanner3D-ROS2/',
        'OCTOPLANNER_PARAMS_FILE': '${DOG_SLAM_GIT_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/OctoPlanner3D-ROS2/config/params.yaml',
        
        # DESKTOP-ypat主机配置 - 地图文件
        'NAV2_DEFAULT_MAP_FILE': "${DOG_SLAM_DATA_HOME}/slam_data/grid_map/map.yaml",
        'POINT_CLOUD_MAP_PATH': '${DOG_SLAM_DATA_HOME}/slam_data/3d_map/1f_down10.pcd',
    },
    'ywj-B250-D3A': {
        # ywj-B250-D3A主机配置 - 全局配置
        'DEFAULT_NAMESPACE': 'rkbot',
        'DEFAULT_USE_SIM_TIME': True,
        'ONLINE_LIDAR': False,

        # ywj-B250-D3A主机配置 - LIO-SAM
        'LIO_SAM_BASE_CODE_PATH': '${DOG_SLAM_GIT_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/LIO-SAM_MID360_ROS2_DOG/',
        'DEFAULT_BAG_PATH': '${DOG_SLAM_GIT_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/LIO-SAM_MID360_ROS2_DOG/',
        'DEFAULT_RELIABILITY_OVERRIDE': '${DOG_SLAM_GIT_HOME}/LIO-SAM_MID360_ROS2_PKG/scripts/reliability_override.yaml',
        'LIO_SAM_DEFAULT_LOAM_SAVE_DIR': '${DOG_SLAM_GIT_HOME}/LIO-SAM_MID360_ROS2_PKG/LOAM/',
        
        # ywj-B250-D3A主机配置 - Nav2
        'NAV2_BASE_CODE_PATH': '${DOG_SLAM_GIT_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/',
        'NAV2_DEFAULT_MAP_FILE': "${DOG_SLAM_DATA_HOME}/slam_data/grid_map/map.yaml",
        'NAV2_DEFAULT_WEB_SCRIPT_PATH': '${DOG_SLAM_GIT_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/web/run_web.sh',
        'NAV2_DEFAULT_BT_XML_PATH': '${DOG_SLAM_GIT_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/navigate_to_pose_w_replanning_and_recovery.xml',
        'NAV2_DEFAULT_BT_XML_3D_PATH': '${DOG_SLAM_GIT_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/navigate_to_pose_w_replanning_and_recovery_3d.xml',
        'NAV2_DEFAULT_PARAMS_FILE': '${DOG_SLAM_GIT_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/nav2_params.yaml',
        'NAV2_DEFAULT_PARAMS_3D_FILE': '${DOG_SLAM_GIT_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/nav2_params_3d.yaml',
        
        # ywj-B250-D3A主机配置 - FAST-LIO
        'FAST_LIO_BASE_CODE_PATH': '${DOG_SLAM_GIT_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/FAST_LIO_ROS2_edit/',
        'FAST_LIO_LIDAR_TYPE': 1,  # 其他主机lidar_type为1
        'FAST_LIO_MAP_FILE_PATH': '${DOG_SLAM_DATA_HOME}/slam_data/pcd/test.pcd',  # 添加的地图文件路径
        'DEFAULT_RELIABILITY_OVERRIDE': '${DOG_SLAM_GIT_HOME}/LIO-SAM_MID360_ROS2_PKG/scripts/reliability_override.yaml',
        'DEFAULT_USE_SIM_TIME': True,
        
        # ywj-B250-D3A主机配置 - Livox MID360
        'LIVOX_MID360_CONFIG': '${DOG_SLAM_GIT_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/livox_ros_driver2/config/MID360_config_gazebo.json',
        
        # ywj-B250-D3A主机配置 - Super-LIO
        'SUPER_LIO_BASE_CODE_PATH': '${DOG_SLAM_GIT_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/Super-LIO/',
        'SUPER_LIO_SAVE_MAP': True,  # 台式机离线开发，不保存地图
        'SUPER_LIO_SAVE_MAP_DIR': '${DOG_SLAM_DATA_HOME}/slam_data/pcd',
        'SUPER_LIO_LIDAR_X': -0.15,  # 雷达x轴偏移量
        'SUPER_LIO_LIDAR_Z': -0.1,  # 雷达z轴偏移量
        'SUPER_LIO_LIDAR_TILT_ANGLE': -30.0,  # 雷达倾斜角度
        
        #SC-PGO
        'SC_PGO_SAVE_DIRECTORY': '${DOG_SLAM_DATA_HOME}/save_data/',
        
        # ywj-B250-D3A主机配置 - OctoPlanner3D
        'OCTOPLANNER_BASE_CODE_PATH': '${DOG_SLAM_GIT_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/OctoPlanner3D-ROS2/',
        'OCTOPLANNER_PARAMS_FILE': '${DOG_SLAM_GIT_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/OctoPlanner3D-ROS2/config/params.yaml',
        
        # ywj-B250-D3A主机配置 - 地图文件
        'NAV2_DEFAULT_MAP_FILE': "${DOG_SLAM_DATA_HOME}/slam_data/grid_map/map.yaml",
        'POINT_CLOUD_MAP_PATH': '${DOG_SLAM_DATA_HOME}/slam_data/3d_map/1f_down10.pcd',
    },
    'orin-nx': {
        # orin-nx主机配置 - 全局配置
        'DEFAULT_NAMESPACE': '',
        'DEFAULT_USE_SIM_TIME': False,
        'ONLINE_LIDAR': True,
        
        # orin-nx主机配置 - LIO-SAM
        'LIO_SAM_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/LIO-SAM_MID360_ROS2_DOG/',
        'DEFAULT_BAG_PATH': '${DOG_SLAM_DATA_HOME}/slam_data/livox_record_tilt_test_crop/',
        'DEFAULT_RELIABILITY_OVERRIDE': '${DOG_SLAM_DATA_HOME}/slam_data/reliability_override.yaml',
        'LIO_SAM_DEFAULT_LOAM_SAVE_DIR': '${DOG_SLAM_DATA_HOME}/slam_data/loam/',
        
        # orin-nx主机配置 - Nav2
        'NAV2_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/',
        'NAV2_DEFAULT_MAP_FILE': "${DOG_SLAM_DATA_HOME}/slam_data/grid_map/map.yaml",
        'NAV2_DEFAULT_WEB_SCRIPT_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/web/run_web.sh',
        'NAV2_DEFAULT_BT_XML_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/navigate_to_pose_w_replanning_and_recovery.xml',
        'NAV2_DEFAULT_BT_XML_3D_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/navigate_to_pose_w_replanning_and_recovery_3d.xml',
        'NAV2_DEFAULT_PARAMS_FILE': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/nav2_params_zg.yaml',
        'NAV2_DEFAULT_PARAMS_3D_FILE': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/nav2_params_zg_3d.yaml',
        
        # orin-nx主机配置 - FAST-LIO
        'FAST_LIO_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/FAST_LIO_ROS2_edit/',
        'FAST_LIO_LIDAR_TYPE': 1,  # 其他主机lidar_type为1
        'FAST_LIO_MAP_FILE_PATH': '${DOG_SLAM_DATA_HOME}/slam_data/pcd/test.pcd',  # 添加的地图文件路径
        
        # orin-nx主机配置 - Livox MID360
        'LIVOX_MID360_CONFIG': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/livox_ros_driver2/config/MID360_config.json',
        
        # orin-nx主机配置 - Super-LIO
        'SUPER_LIO_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/Super-LIO/',
        'SUPER_LIO_SAVE_MAP': True,  # 在线机器人需要保存地图
        'SUPER_LIO_SAVE_MAP_DIR': '${DOG_SLAM_DATA_HOME}/slam_data/pcd',
        'SUPER_LIO_LIDAR_X': -0.3,  # 雷达x轴偏移量
        'SUPER_LIO_LIDAR_Z': -0.2,  # 雷达z轴偏移量
        'SUPER_LIO_LIDAR_TILT_ANGLE': -7.0,  # 雷达倾斜角度

        #SC-PGO
        'SC_PGO_SAVE_DIRECTORY': '${DOG_SLAM_DATA_HOME}/save_data/',
        
        # orin-nx主机配置 - OctoPlanner3D
        'OCTOPLANNER_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/OctoPlanner3D-ROS2/',
        'OCTOPLANNER_PARAMS_FILE': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/OctoPlanner3D-ROS2/config/params.yaml',
        
        # orin-nx主机配置 - 地图文件
        'NAV2_DEFAULT_MAP_FILE': "${DOG_SLAM_DATA_HOME}/slam_data/grid_map/map.yaml",
        'POINT_CLOUD_MAP_PATH': '${DOG_SLAM_DATA_HOME}/slam_data/3d_map/3dmap.pcd',
    }
}

# 默认配置（当主机名不在配置字典中时使用）
default_config = {
    'DEFAULT_NAMESPACE': '',
    'DEFAULT_USE_SIM_TIME': True,
    'ONLINE_LIDAR': False,

    # LIO-SAM 默认配置
    'ONLINE_LIDAR': False,
    'LIO_SAM_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/LIO-SAM_MID360_ROS2_DOG/',
    'DEFAULT_BAG_PATH': '${DOG_SLAM_DATA_HOME}/slam_data/livox_record_new/',
    'DEFAULT_RELIABILITY_OVERRIDE': '${DOG_SLAM_DATA_HOME}/slam_data/reliability_override.yaml',
    'LIO_SAM_DEFAULT_LOAM_SAVE_DIR': '${DOG_SLAM_DATA_HOME}/slam_data/loam/',
    
    # Nav2 默认配置
    'NAV2_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/',
    'NAV2_DEFAULT_MAP_FILE': "${DOG_SLAM_DATA_HOME}/slam_data/grid_map/map.yaml",
    'NAV2_DEFAULT_WEB_SCRIPT_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/web/run_web.sh',
    'NAV2_DEFAULT_BT_XML_PATH': '/opt/ros/humble/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml',
    'NAV2_DEFAULT_BT_XML_3D_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/navigate_to_pose_w_replanning_and_recovery_3d.xml',
    'NAV2_DEFAULT_PARAMS_FILE': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/nav2_params.yaml',
    'NAV2_DEFAULT_PARAMS_3D_FILE': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/nav2_dog_slam/config/nav2_params_3d.yaml',
    
    # FAST-LIO 默认配置
    'FAST_LIO_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/FAST_LIO_ROS2_edit/',
    'FAST_LIO_LIDAR_TYPE': 1,  # 默认lidar_type为1
    'FAST_LIO_MAP_FILE_PATH': '${DOG_SLAM_DATA_HOME}/slam_data/pcd/test.pcd',  # 默认地图文件路径
    'DEFAULT_RELIABILITY_OVERRIDE': '${DOG_SLAM_DATA_HOME}/slam_data/reliability_override.yaml',
    'DEFAULT_USE_SIM_TIME': True,
    
    # Livox MID360 默认配置
    'LIVOX_MID360_CONFIG': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/livox_ros_driver2/config/MID360_config.json',
    
    # Super-LIO 默认配置
    'SUPER_LIO_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/Super-LIO/',
    'SUPER_LIO_SAVE_MAP': True,  # 默认保存地图
    'SUPER_LIO_SAVE_MAP_DIR': '${DOG_SLAM_DATA_HOME}/slam_data/pcd',
    'SUPER_LIO_LIDAR_X': -0.07,  # 雷达x轴偏移量
    'SUPER_LIO_LIDAR_Z': -0.1,  # 雷达z轴偏移量
    'SUPER_LIO_LIDAR_TILT_ANGLE': -0.0,  # 雷达倾斜角度
    
    #SC-PGO
    'SC_PGO_SAVE_DIRECTORY': '${DOG_SLAM_DATA_HOME}/save_data/',
    
    # OctoPlanner3D 默认配置
    'OCTOPLANNER_BASE_CODE_PATH': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/OctoPlanner3D-ROS2/',
    'OCTOPLANNER_PARAMS_FILE': '${DOG_SLAM_HOME}/LIO-SAM_MID360_ROS2_PKG/ros2/src/OctoPlanner3D-ROS2/config/params.yaml',
    
    # 地图文件默认配置
    'NAV2_DEFAULT_MAP_FILE': "${DOG_SLAM_DATA_HOME}/slam_data/grid_map/map.yaml",
    'POINT_CLOUD_MAP_PATH': '${DOG_SLAM_DATA_HOME}/slam_data/3d_map/3dmap.pcd',
}

# 根据当前主机名选择配置
selected_config = config_by_machine.get(current_machine, default_config)


def _expand_profile_value(value):
    """展开 profile 中的路径环境变量和 ~，不改变非字符串配置。"""
    if not isinstance(value, str):
        return value
    return os.path.expanduser(os.path.expandvars(value))


selected_config = {
    key: _expand_profile_value(value)
    for key, value in selected_config.items()
}

# ========== 导出LIO-SAM配置参数 ==========
# 允许用环境变量覆盖主机 profile 的 namespace（如本地 Gazebo 仿真需根命名空间：DOG_SLAM_NAMESPACE=）
DEFAULT_NAMESPACE = os.environ.get('DOG_SLAM_NAMESPACE', selected_config['DEFAULT_NAMESPACE'])
ONLINE_LIDAR = selected_config['ONLINE_LIDAR']
LIO_SAM_BASE_CODE_PATH = selected_config['LIO_SAM_BASE_CODE_PATH']
DEFAULT_BAG_PATH = selected_config['DEFAULT_BAG_PATH']
DEFAULT_RELIABILITY_OVERRIDE = selected_config['DEFAULT_RELIABILITY_OVERRIDE']
LIO_SAM_DEFAULT_LOAM_SAVE_DIR = selected_config['LIO_SAM_DEFAULT_LOAM_SAVE_DIR']

DEFAULT_USE_SIM_TIME = selected_config['DEFAULT_USE_SIM_TIME']
DEFAULT_USE_SIM_TIME_STRING = 'true'
if not DEFAULT_USE_SIM_TIME:
    DEFAULT_USE_SIM_TIME_STRING = 'false'


# 导出 Livox MID360 配置参数
LIVOX_MID360_CONFIG = selected_config['LIVOX_MID360_CONFIG']



# 导出SLAM算法选择参数
SLAM_ALGORITHM = SLAM_ALGORITHM

# ========== 导出Nav2配置参数 ==========
NAV2_BASE_CODE_PATH = selected_config['NAV2_BASE_CODE_PATH']
NAV2_DEFAULT_MAP_FILE = selected_config['NAV2_DEFAULT_MAP_FILE']
NAV2_DEFAULT_WEB_SCRIPT_PATH = selected_config['NAV2_DEFAULT_WEB_SCRIPT_PATH']
NAV2_DEFAULT_BT_XML_PATH = selected_config['NAV2_DEFAULT_BT_XML_PATH']
NAV2_DEFAULT_BT_XML_3D_PATH = selected_config['NAV2_DEFAULT_BT_XML_3D_PATH']
NAV2_DEFAULT_PARAMS_FILE = selected_config['NAV2_DEFAULT_PARAMS_FILE']
NAV2_DEFAULT_PARAMS_3D_FILE = selected_config['NAV2_DEFAULT_PARAMS_3D_FILE']

# ========== 导出FAST-LIO配置参数 ==========
FAST_LIO_BASE_CODE_PATH = selected_config['FAST_LIO_BASE_CODE_PATH']
FAST_LIO_LIDAR_TYPE = selected_config['FAST_LIO_LIDAR_TYPE']
FAST_LIO_MAP_FILE_PATH = selected_config['FAST_LIO_MAP_FILE_PATH']
DEFAULT_RELIABILITY_OVERRIDE = selected_config['DEFAULT_RELIABILITY_OVERRIDE']

# ========== 导出Super-LIO配置参数 ==========
SUPER_LIO_BASE_CODE_PATH = selected_config['SUPER_LIO_BASE_CODE_PATH']
SUPER_LIO_SAVE_MAP = selected_config['SUPER_LIO_SAVE_MAP']
SUPER_LIO_SAVE_MAP_DIR = selected_config['SUPER_LIO_SAVE_MAP_DIR']
SUPER_LIO_LIDAR_X = selected_config['SUPER_LIO_LIDAR_X']
SUPER_LIO_LIDAR_Z = selected_config['SUPER_LIO_LIDAR_Z']
SUPER_LIO_LIDAR_TILT_ANGLE = selected_config['SUPER_LIO_LIDAR_TILT_ANGLE']

# ========== 导出SC-PGO配置参数 ==========
SC_PGO_SAVE_DIRECTORY = selected_config['SC_PGO_SAVE_DIRECTORY']

# ========== 导出OctoPlanner配置参数 ==========
OCTOPLANNER_BASE_CODE_PATH = selected_config['OCTOPLANNER_BASE_CODE_PATH']
POINT_CLOUD_MAP_PATH = os.environ.get('DOG_SLAM_POINT_CLOUD_MAP', selected_config['POINT_CLOUD_MAP_PATH'])
OCTOPLANNER_PCD_FILE_PATH = POINT_CLOUD_MAP_PATH  # 兼容性：保持原有变量名
OCTOPLANNER_PARAMS_FILE = selected_config['OCTOPLANNER_PARAMS_FILE']

# ========== 导出Lidar Localization配置参数 ==========
LOCALIZATION_MAP_PATH = POINT_CLOUD_MAP_PATH  # 兼容性：保持原有变量名

# ========== 坐标系名称配置 ==========
MAP_FRAME = 'map'
ODOM_FRAME = 'odom'
BASE_LINK_FRAME = 'base_link'
LIVOX_FRAME = 'livox_frame'

# ========== 话题名称配置 ==========
ODOM_TOPIC = '/odometry/global'
# SCAN_TOPIC = '/scan'
CMD_VEL_TOPIC = '/cmd_vel'
LIDAR_TOPIC = '/livox/lidar'
IMU_TOPIC = '/livox/imu'

# ========== 服务名称配置 ==========
INITIAL_POSE_SERVICE = '/initialpose'
GOAL_POSE_SERVICE = '/goal_pose'

# ========== Nav2参数文件自动更新 ==========
def update_nav2_params():
    """自动更新nav2_params.yaml中的配置"""
    # 仿真（gazebo/gazebo_gt）只更新 _sim 配置，避免改动实机 nav2_params_3d.yaml
    is_sim = str(SLAM_ALGORITHM).endswith('gazebo') or str(SLAM_ALGORITHM) == 'gazebo_gt'
    sim_3d_params = os.path.join(
        os.path.dirname(NAV2_DEFAULT_PARAMS_3D_FILE), 'nav2_params_3d_sim.yaml')
    params_paths = [NAV2_DEFAULT_PARAMS_FILE]
    if is_sim and os.path.exists(sim_3d_params):
        params_paths.append(sim_3d_params)
    else:
        params_paths.append(NAV2_DEFAULT_PARAMS_3D_FILE)
    for nav2_params_path in params_paths:
        if not os.path.exists(nav2_params_path):
            continue
        # 根据文件名选择使用2D还是3D的行为树
        is_3d = '3d' in os.path.basename(nav2_params_path).lower()
        bt_xml_path = NAV2_DEFAULT_BT_XML_3D_PATH if is_3d else NAV2_DEFAULT_BT_XML_PATH
        through_poses_bt_xml_path = os.path.join(
            os.path.dirname(bt_xml_path),
            'navigate_through_poses_w_replanning_and_recovery_3d.xml')
        try:
            with open(nav2_params_path, 'r') as file:
                lines = file.readlines()
            has_through_poses_bt = any(
                line.lstrip().startswith('default_nav_through_poses_bt_xml:') and
                '""' not in line.split(':', 1)[1]
                for line in lines)
            with open(nav2_params_path, 'w') as file:
                for line in lines:
                    if '      use_sim_time' in line:
                        file.write(f'      use_sim_time: {DEFAULT_USE_SIM_TIME_STRING}\n')
                    elif '    use_sim_time:' in line:
                        file.write(f'    use_sim_time: {DEFAULT_USE_SIM_TIME_STRING}\n')
                    elif '      input_pcd:' in line:
                        file.write(f'      input_pcd: "{OCTOPLANNER_PCD_FILE_PATH}"\n')
                    elif '    input_pcd:' in line:
                        file.write(f'    input_pcd: "{OCTOPLANNER_PCD_FILE_PATH}"  # 默认路径，可被global_config覆盖\n')
                    elif 'yaml_filename:' in line:
                        file.write(f'    yaml_filename: {NAV2_DEFAULT_MAP_FILE}\n')
                    elif 'default_nav_to_pose_bt_xml:' in line:
                        file.write(f'    default_nav_to_pose_bt_xml: "{bt_xml_path}"\n')
                    elif ('default_nav_through_poses_bt_xml:' in line and is_3d and
                          not has_through_poses_bt):
                        file.write(
                            '    default_nav_through_poses_bt_xml: '
                            f'"{through_poses_bt_xml_path}"\n')
                    else:
                        file.write(line)
            print(f"Nav2参数文件已更新: {nav2_params_path}")
        except Exception as e:
            print(f"更新Nav2参数文件 {nav2_params_path} 时出错: {e}")

# ========== FAST-LIO参数文件自动更新 ==========
def update_lio_params():
    """自动更新FAST-LIO的所有配置文件"""
    import glob
    # 获取所有yaml配置文件
    config_dir = os.path.join(FAST_LIO_BASE_CODE_PATH, 'config')
    if os.path.exists(config_dir):
        yaml_files = glob.glob(os.path.join(config_dir, "mid360.yaml"))
        for yaml_file in yaml_files:
            try:
                with open(yaml_file, 'r') as file:
                    lines = file.readlines()
                with open(yaml_file, 'w') as file:
                    for line in lines:
                        if 'lidar_type:' in line:
                            file.write(f'            lidar_type: {FAST_LIO_LIDAR_TYPE}\n')
                        elif 'map_file_path:' in line:
                            # 更新所有的map_file_path
                            file.write(f'        map_file_path: "{FAST_LIO_MAP_FILE_PATH}"\n')
                        else:
                            file.write(line)
                print(f"FAST-LIO参数文件已更新: {yaml_file}")
            except Exception as e:
                print(f"更新FAST-LIO参数文件 {yaml_file} 时出错: {e}")


    config_dir = os.path.join(FAST_LIO_BASE_CODE_PATH, '../point_lio_ros2/config')
    if os.path.exists(config_dir):
        yaml_files = glob.glob(os.path.join(config_dir, "mid360.yaml"))
        for yaml_file in yaml_files:
            try:
                with open(yaml_file, 'r') as file:
                    lines = file.readlines()
                with open(yaml_file, 'w') as file:
                    for line in lines:
                        if 'lidar_type:' in line:
                            file.write(f'            lidar_type: {FAST_LIO_LIDAR_TYPE}\n')
                        else:
                            file.write(line)
                print(f"POINT-LIO参数文件已更新: {yaml_file}")
            except Exception as e:
                print(f"更新POINT-LIO参数文件 {yaml_file} 时出错: {e}")

# ========== Super-LIO参数文件自动更新 ==========
def update_super_lio_params():
    """自动更新Super-LIO的配置文件"""
    import glob
    # 获取所有yaml配置文件
    config_dir = os.path.join(SUPER_LIO_BASE_CODE_PATH, 'src/super_lio/config')
    if os.path.exists(config_dir):
        yaml_files = glob.glob(os.path.join(config_dir, "livox_360.yaml"))
        for yaml_file in yaml_files:
            try:
                with open(yaml_file, 'r') as file:
                    lines = file.readlines()
                with open(yaml_file, 'w') as file:
                    for line in lines:
                        if 'lio.map.save_map:' in line:
                            file.write(f'    lio.map.save_map: {str(SUPER_LIO_SAVE_MAP).lower()}\n')
                        elif 'lio.map.save_map_dir:' in line:
                            file.write(f'    lio.map.save_map_dir: "{SUPER_LIO_SAVE_MAP_DIR}"\n')
                        else:
                            file.write(line)
                print(f"Super-LIO参数文件已更新: {yaml_file}")
            except Exception as e:
                print(f"更新Super-LIO参数文件 {yaml_file} 时出错: {e}")

# ========== OctoPlanner3D参数文件自动更新 ==========
def update_octoplanner_params():
    """自动更新OctoPlanner3D的配置文件"""
    config_dir = os.path.join(OCTOPLANNER_BASE_CODE_PATH, 'config')
    if os.path.exists(config_dir):
        yaml_file = os.path.join(config_dir, "params.yaml")
        if os.path.exists(yaml_file):
            try:
                with open(yaml_file, 'r') as file:
                    lines = file.readlines()
                with open(yaml_file, 'w') as file:
                    for line in lines:
                        if 'input_pcd:' in line:
                            file.write(f'    input_pcd: "{OCTOPLANNER_PCD_FILE_PATH}"  # 默认路径，可被global_config覆盖\n')
                        else:
                            file.write(line)
                print(f"OctoPlanner3D参数文件已更新: {yaml_file}")
            except Exception as e:
                print(f"更新OctoPlanner3D参数文件 {yaml_file} 时出错: {e}")

# 导入时自动更新Nav2参数
update_nav2_params()

# 导入时自动更新FAST-LIO参数
update_lio_params()

# 导入时自动更新Super-LIO参数
update_super_lio_params()

# 导入时自动更新OctoPlanner3D参数
update_octoplanner_params()