#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Gazebo odom 真值桥：odom -> TF + /pcl_pose（无 localization 的仿真导航用）。

在线机器狗由 lidar_localization 发布:
  - TF map -> odom
  - /pcl_pose (geometry_msgs/PoseWithCovarianceStamped, frame_id=map,
               QoS RELIABLE + TRANSIENT_LOCAL, depth=1)
仿真里不跑定位节点，按 task_dispatcher 无人机仿真（sim_pcl_pose_bridge）同一思路，
直接用 Gazebo DiffDrive 的 odom 真值补齐在线链路认的位姿接口：
  <odom-topic> (nav_msgs/Odometry, odom -> base_footprint_gazebo)
    -> TF <odom-frame> -> <base-frame>（位姿真值，供 nav2/OctoPlanner 使用）
    -> <pose-topic>（与在线 /pcl_pose 同载荷、同 QoS，供 task_dispatcher / web 使用）

map 与 odom 原点对齐，map->odom 恒等变换由 launch 中的静态 TF 发布，
因此 odom 下的位姿即 map 下的位姿，/pcl_pose 直接取 odom.pose.pose。

用法（通常由 launch 拉起）：
    python3 gazebo_odom_truth_bridge.py --odom-topic /odom --pose-topic /pcl_pose
"""

import argparse
import sys

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description='Gazebo odom 真值 -> TF + /pcl_pose 桥（仿真导航用）')
    parser.add_argument('--odom-topic', default='/odom',
                        help='Gazebo 真值里程计话题（odom -> base_footprint_gazebo）')
    parser.add_argument('--pose-topic', action='append', default=None,
                        help='输出的位姿话题（可重复指定，默认 /pcl_pose）')
    parser.add_argument('--map-frame', default='map',
                        help='/pcl_pose 的 header.frame_id（与在线定位一致用 map）')
    parser.add_argument('--odom-frame', default='odom',
                        help='发布 TF 的父帧（odom）')
    parser.add_argument('--base-frame', default='base_footprint',
                        help='发布 TF 的子帧（nav2 期望的 base_footprint）')
    parser.add_argument('--publish-tf', default='true', choices=['true', 'false'],
                        help='是否由 odom 发布 odom -> base_footprint TF')
    parser.add_argument('--publish-pose', default='true', choices=['true', 'false'],
                        help='是否发布 /pcl_pose')
    parser.add_argument('--use-sim-time', default='true', choices=['true', 'false'],
                        help='是否跟随 Gazebo 仿真时钟（仿真必须 true）')
    return parser.parse_known_args()


def main() -> int:
    args, _ = parse_args()
    pose_topics = args.pose_topic or ['/pcl_pose']

    # launch_ros 会追加 --ros-args/-r 等参数（如 __node 重映射），只把 ROS 参数段交给 rclpy
    rclpy_args = [sys.argv[0]]
    if '--ros-args' in sys.argv:
        rclpy_args += sys.argv[sys.argv.index('--ros-args'):]
    rclpy.init(args=rclpy_args)
    use_sim_time = args.use_sim_time.lower() == 'true'
    node = Node('gazebo_odom_truth_bridge',
                parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, use_sim_time)])
    logger = node.get_logger()

    publish_tf = args.publish_tf.lower() == 'true'
    publish_pose = args.publish_pose.lower() == 'true'

    tf_broadcaster = TransformBroadcaster(node) if publish_tf else None

    # 与 lidar_localization 的 /pcl_pose 及 task_dispatcher 订阅端成对：
    # RELIABLE + TRANSIENT_LOCAL + depth=1（晚加入的订阅者也能拿到最近一帧）
    pose_qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        depth=1,
    )
    pose_pubs = [node.create_publisher(PoseWithCovarianceStamped, topic, pose_qos)
                 for topic in pose_topics] if publish_pose else []

    count = 0

    def on_odom(msg: Odometry) -> None:
        nonlocal count
        stamp = msg.header.stamp
        pose = msg.pose.pose

        if tf_broadcaster is not None:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = args.odom_frame
            tf_msg.child_frame_id = args.base_frame
            tf_msg.transform.translation.x = pose.position.x
            tf_msg.transform.translation.y = pose.position.y
            tf_msg.transform.translation.z = pose.position.z
            tf_msg.transform.rotation = pose.orientation
            tf_broadcaster.sendTransform(tf_msg)

        if pose_pubs:
            pose_msg = PoseWithCovarianceStamped()
            pose_msg.header.stamp = stamp
            pose_msg.header.frame_id = args.map_frame
            pose_msg.pose.pose = pose
            for pub in pose_pubs:
                pub.publish(pose_msg)

        count += 1
        if count == 1 or count % 100 == 0:
            logger.info(
                'odom 真值 %d 帧: x=%.2f y=%.2f z=%.2f -> TF %s->%s, pose=%s, frame=%s' % (
                    count, pose.position.x, pose.position.y, pose.position.z,
                    args.odom_frame, args.base_frame, ','.join(pose_topics), args.map_frame))

    # 必须保留引用，否则 rclpy 会回收订阅对象导致订阅失效
    odom_subscription = node.create_subscription(Odometry, args.odom_topic, on_odom, 10)
    logger.info('真值桥: odom=%s -> TF %s->%s (%s), /pcl_pose=%s (frame=%s, use_sim_time=%s)' % (
        args.odom_topic, args.odom_frame, args.base_frame,
        'on' if publish_tf else 'off',
        ','.join(pose_topics) if publish_pose else 'off',
        args.map_frame, use_sim_time))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        del odom_subscription
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
