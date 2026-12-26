#!/usr/bin/env python3
"""
单终端联合键盘控制：方向键控制机器狗（/dog/cmd_vel），
w/x/a/d/i/,/j/l 与 r/t/y/v/n/b/s/k 控制 rkdrone 无人机（与 multirotor_keyboard_control 一致）。

运行（需要已 source 机器狗工作区与 XTDrone2 工作区）：
  ros2 run livox_gazebo_garden joint_keyboard_control.py
"""

import os
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

try:
    from rkdrone_msgs.srv import RKDroneCmd
except ImportError:
    RKDroneCmd = None


HELP = """
===== 联合键盘控制 (Ctrl-C 退出) =====
【机器狗 /dog/cmd_vel】方向键:
  ↑ / ↓ : 前进 / 后退      ← / → : 左转 / 右转      空格 : 停车
【无人机 /rkdrone{x500_depth_0/}】与 rkdrone 原键盘一致:
  w / x : 前进 / 后退加减速     a / d : 左 / 右平移加减速
  i / , : 上升 / 下降加减速     j / l : 左 / 右偏航加减速
  r : RTL 返航    t / y : ARM / DISARM    v / n : TAKEOFF / LAND
  b : OFFBOARD    s / k : HOVER 悬停（同时清零无人机速度指令）
=====================================
"""

ARROWS = {
    b'\x1b[A': 'UP',
    b'\x1b[B': 'DOWN',
    b'\x1b[C': 'RIGHT',
    b'\x1b[D': 'LEFT',
}

DRONE_ACTIONS = {
    'r': 'RTL',
    't': 'ARM',
    'y': 'DISARM',
    'v': 'TAKEOFF',
    'n': 'LAND',
    'b': 'OFFBOARD',
    's': 'HOVER',
    'k': 'HOVER',
}


def _clip(value, limit):
    return max(-limit, min(limit, value))


class JointKeyboardControl(Node):
    def __init__(self):
        super().__init__('joint_keyboard_control')

        self.declare_parameter('dog_cmd_topic', '/dog/cmd_vel')
        self.declare_parameter('dog_linear_step', 0.05)
        self.declare_parameter('dog_angular_step', 0.2)
        self.declare_parameter('dog_max_linear', 0.5)
        self.declare_parameter('dog_max_angular', 1.5)

        self.declare_parameter('drone_model', 'x500_depth')
        self.declare_parameter('drone_id', 0)
        self.declare_parameter('drone_namespace', '')
        self.declare_parameter('drone_linear_velocity_step', 0.05)
        self.declare_parameter('drone_angular_velocity_step', 0.1)
        self.declare_parameter('drone_max_linear_velocity', 2.0)
        self.declare_parameter('drone_max_angular_velocity', 1.0)

        self.declare_parameter('publish_rate', 10.0)

        p = lambda name: self.get_parameter(name).value
        self.dog_linear_step = float(p('dog_linear_step'))
        self.dog_angular_step = float(p('dog_angular_step'))
        self.dog_max_linear = float(p('dog_max_linear'))
        self.dog_max_angular = float(p('dog_max_angular'))
        self.publish_rate = float(p('publish_rate'))

        model = str(p('drone_model'))
        if model.startswith('gz_'):
            model = model[3:]
        drone_id = int(p('drone_id'))
        ns = str(p('drone_namespace'))
        self.drone_ns = ns if ns else f'/{model}_{drone_id}/'

        self.drone_linear_step = float(p('drone_linear_velocity_step'))
        self.drone_angular_step = float(p('drone_angular_velocity_step'))
        self.drone_max_linear = float(p('drone_max_linear_velocity'))
        self.drone_max_angular = float(p('drone_max_angular_velocity'))

        # 机器狗速度
        self.dog_forward = 0.0
        self.dog_angular = 0.0
        # 无人机速度（flu：x 前、y 左、z 上、yaw 逆时针）
        self.forward = 0.0
        self.leftward = 0.0
        self.upward = 0.0
        self.angular = 0.0

        self.dog_pub = self.create_publisher(Twist, str(p('dog_cmd_topic')), 10)
        self.drone_pub = self.create_publisher(Twist, f'/rkdrone{self.drone_ns}cmd_vel_flu', 10)
        self.cmd_service = f'/rkdrone{self.drone_ns}cmd'
        self.cmd_client = None
        if RKDroneCmd is not None:
            self.cmd_client = self.create_client(RKDroneCmd, self.cmd_service)

    # ---------------- 键盘解析 ----------------
    @staticmethod
    def _parse(buf):
        keys = []
        while buf:
            if buf[0] == 0x1b:
                if len(buf) < 3:
                    break  # 等待方向键剩余字节
                seq = bytes(buf[:3])
                del buf[:3]
                if seq in ARROWS:
                    keys.append(ARROWS[seq])
                continue
            b = buf[0]
            del buf[:1]
            keys.append('CTRL_C' if b == 0x03 else chr(b))
        return keys

    def _handle_key(self, key):
        # 机器狗：方向键 + 空格
        if key == 'UP':
            self.dog_forward += self.dog_linear_step
        elif key == 'DOWN':
            self.dog_forward -= self.dog_linear_step
        elif key == 'LEFT':
            self.dog_angular += self.dog_angular_step
        elif key == 'RIGHT':
            self.dog_angular -= self.dog_angular_step
        elif key == ' ':
            self.dog_forward = 0.0
            self.dog_angular = 0.0
        # 无人机：速度键
        elif key == 'w':
            self.forward += self.drone_linear_step
        elif key == 'x':
            self.forward -= self.drone_linear_step
        elif key == 'a':
            self.leftward += self.drone_linear_step
        elif key == 'd':
            self.leftward -= self.drone_linear_step
        elif key == 'i':
            self.upward += self.drone_linear_step
        elif key == ',':
            self.upward -= self.drone_linear_step
        elif key == 'j':
            self.angular += self.drone_angular_step
        elif key == 'l':
            self.angular -= self.drone_angular_step
        # 无人机：动作键
        elif key in DRONE_ACTIONS:
            command = DRONE_ACTIONS[key]
            if command == 'HOVER':
                self.forward = 0.0
                self.leftward = 0.0
                self.upward = 0.0
                self.angular = 0.0
            self._call_drone_cmd(command)
        else:
            return

        self.dog_forward = _clip(self.dog_forward, self.dog_max_linear)
        self.dog_angular = _clip(self.dog_angular, self.dog_max_angular)
        self.forward = _clip(self.forward, self.drone_max_linear)
        self.leftward = _clip(self.leftward, self.drone_max_linear)
        self.upward = _clip(self.upward, self.drone_max_linear)
        self.angular = _clip(self.angular, self.drone_max_angular)

        print(
            f'\r狗[前进 {self.dog_forward:+.2f} 偏航 {self.dog_angular:+.2f}]  '
            f'机[前 {self.forward:+.2f} 左 {self.leftward:+.2f} 上 {self.upward:+.2f} 偏航 {self.angular:+.2f}]   ',
            end='', flush=True,
        )

    def _call_drone_cmd(self, command):
        if self.cmd_client is None:
            self.get_logger().warn('未导入 rkdrone_msgs，无人机动作键不可用（请先 source XTDrone2 工作区）')
            return
        self.get_logger().info(f'无人机指令: {command}')
        req = RKDroneCmd.Request()
        req.command = command
        future = self.cmd_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        if future.done():
            result = future.result()
            if result is not None and not result.success:
                self.get_logger().warn(f'指令 {command} 返回失败')
        else:
            self.get_logger().warn(f'指令 {command} 服务调用超时: {self.cmd_service}')

    def _publish(self):
        dog_msg = Twist()
        dog_msg.linear.x = self.dog_forward
        dog_msg.angular.z = self.dog_angular
        self.dog_pub.publish(dog_msg)

        drone_msg = Twist()
        drone_msg.linear.x = self.forward
        drone_msg.linear.y = self.leftward
        drone_msg.linear.z = self.upward
        drone_msg.angular.z = self.angular
        self.drone_pub.publish(drone_msg)

    def run(self):
        print(HELP, flush=True)
        if RKDroneCmd is None:
            self.get_logger().warn('未找到 rkdrone_msgs，仅机器狗方向键可用')
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        buf = bytearray()
        period = 1.0 / self.publish_rate
        next_pub = time.monotonic()
        try:
            tty.setraw(fd)
            while rclpy.ok():
                timeout = max(0.0, next_pub - time.monotonic())
                readable, _, _ = select.select([fd], [], [], timeout)
                if readable:
                    data = os.read(fd, 64)
                    if not data:
                        break
                    buf.extend(data)
                    quit_now = False
                    for key in self._parse(buf):
                        if key == 'CTRL_C':
                            quit_now = True
                            break
                        self._handle_key(key)
                    if quit_now:
                        break
                if time.monotonic() >= next_pub:
                    self._publish()
                    next_pub = time.monotonic() + period
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
            print()


def main(args=None):
    rclpy.init(args=args)
    node = JointKeyboardControl()
    try:
        node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
