"""ROS 接口层: 订阅下位机状态, 发布速度指令。

订阅回调在 rclpy executor 线程中执行, 只把最新消息存到带锁的字段里;
Qt 主线程用定时器取最新值刷新界面, 避免跨线程操作 Qt 控件。
"""

import threading

import rclpy
from geometry_msgs.msg import Twist
from mcu_msgs.msg import McuState
from rclpy.node import Node

from .common import (
    ANGULAR_ACCEL,
    ANGULAR_DECEL,
    ANGULAR_SPEED,
    CMD_VEL_TOPIC,
    LATERAL_ACCEL,
    LATERAL_DECEL,
    LATERAL_SPEED,
    LINEAR_ACCEL,
    LINEAR_DECEL,
    LINEAR_SPEED,
    MCU_STATE_TOPIC,
    PUBLISH_RATE,
)


class StatusGuiNode(Node):
    """下位机状态显示 + 速度指令发布。"""

    def __init__(self):
        super().__init__('mcu_status_gui')

        self.declare_parameter('cmd_vel_topic', CMD_VEL_TOPIC)
        self.declare_parameter('mcu_state_topic', MCU_STATE_TOPIC)
        self.declare_parameter('linear_speed', LINEAR_SPEED)     # 前后最大速度 m/s
        self.declare_parameter('lateral_speed', LATERAL_SPEED)   # 左右最大速度 m/s
        self.declare_parameter('angular_speed', ANGULAR_SPEED)   # 偏航最大角速度 rad/s
        self.declare_parameter('linear_accel', LINEAR_ACCEL)     # 前后加速度 m/s²
        self.declare_parameter('linear_decel', LINEAR_DECEL)     # 前后减速度 m/s²
        self.declare_parameter('lateral_accel', LATERAL_ACCEL)   # 左右加速度 m/s²
        self.declare_parameter('lateral_decel', LATERAL_DECEL)   # 左右减速度 m/s²
        self.declare_parameter('angular_accel', ANGULAR_ACCEL)   # 偏航角加速度 rad/s²
        self.declare_parameter('angular_decel', ANGULAR_DECEL)   # 偏航角减速度 rad/s²
        self.declare_parameter('publish_rate', PUBLISH_RATE)     # 速度指令频率 Hz

        self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.mcu_state_topic = self.get_parameter('mcu_state_topic').value
        self.linear_speed = self.get_parameter('linear_speed').value
        self.lateral_speed = self.get_parameter('lateral_speed').value
        self.angular_speed = self.get_parameter('angular_speed').value
        self.linear_accel = self.get_parameter('linear_accel').value
        self.linear_decel = self.get_parameter('linear_decel').value
        self.lateral_accel = self.get_parameter('lateral_accel').value
        self.lateral_decel = self.get_parameter('lateral_decel').value
        self.angular_accel = self.get_parameter('angular_accel').value
        self.angular_decel = self.get_parameter('angular_decel').value
        self.publish_rate = self.get_parameter('publish_rate').value

        self._publisher = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self._subscription = self.create_subscription(
            McuState, self.mcu_state_topic, self._on_mcu_state, 10)

        # 最新下位机状态与互斥锁 (订阅回调与 GUI 线程可能并发访问)
        self._lock = threading.Lock()
        self._latest_state = None
        # 是否发布过速度指令, 用于退出时决定是否补发零速
        self._published = False

        self.get_logger().info(f'状态话题: {self.mcu_state_topic}')
        self.get_logger().info(f'速度话题: {self.cmd_vel_topic}')

    def _on_mcu_state(self, msg):
        """订阅回调: 仅保存最新消息, 界面刷新由 GUI 定时器完成。"""
        with self._lock:
            self._latest_state = msg

    def latest_state(self):
        """返回最近一次收到的 McuState, 尚未收到时返回 None。"""
        with self._lock:
            return self._latest_state

    def publish_twist(self, linear_x, linear_y, angular_z):
        """发布速度指令。rclpy publisher 线程安全, 可直接从 Qt 线程调用。"""
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.linear.y = float(linear_y)
        msg.angular.z = float(angular_z)
        self._publisher.publish(msg)
        self._published = True

    def shutdown(self):
        """退出时若发布过速度指令则补一条零速, 再销毁节点。"""
        if rclpy.ok() and self._published:
            self.publish_twist(0.0, 0.0, 0.0)
        self.destroy_node()
