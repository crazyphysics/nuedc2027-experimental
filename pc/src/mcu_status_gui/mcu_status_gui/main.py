"""进程入口: 启动 GUI 与后台 ROS 线程。"""

import signal
import sys
import threading

import rclpy
from PyQt5.QtWidgets import QApplication
from rclpy.executors import SingleThreadedExecutor

from .key_teleop import (AXES_TWO_WHEEL, BOOST_KEYS_TWO_WHEEL,
                         KEY_BINDINGS_TWO_WHEEL, STOP_KEYS_TWO_WHEEL,
                         KeyTeleop)
from .main_window import MainWindow
from .status_node import StatusGuiNode


def main():
    rclpy.init()

    # 只把程序名交给 Qt: --ros-args 等参数由 rclpy 解析。
    app = QApplication([sys.argv[0]])

    node = StatusGuiNode()

    # ROS 回调放到后台线程执行, Qt 主线程只通过 latest_state() 取最新消息。
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    # 窗口引用先占位: publish 回调需要访问窗口的启用状态
    window_ref = [None]

    def publish(linear_x, linear_y, angular_z):
        window = window_ref[0]
        # 未启用速度控制时丢弃一切发布 (含斜坡回零)
        if window is None or not window.control_enabled():
            return
        node.publish_twist(linear_x, linear_y, angular_z)
        window.show_velocity(linear_x, linear_y, angular_z)

    # 二轮底盘只有 linear_x 与 angular_z 两个轴
    all_limits = {
        'linear_x': (node.linear_speed, node.linear_accel,
                     node.linear_decel),
        'angular_z': (node.angular_speed, node.angular_accel,
                      node.angular_decel),
    }
    teleop = KeyTeleop(
        publish=publish,
        axis_limits={axis: all_limits[axis] for axis in AXES_TWO_WHEEL},
        rate_hz=node.publish_rate,
        bindings=KEY_BINDINGS_TWO_WHEEL,
        axes=AXES_TWO_WHEEL,
        stop_keys=STOP_KEYS_TWO_WHEEL,
        boost_keys=BOOST_KEYS_TWO_WHEEL,
    )
    window = MainWindow(node, teleop)
    window_ref[0] = window

    window.show()

    # Ctrl+C: 让 Qt 事件循环退出
    signal.signal(signal.SIGINT, lambda *_: app.quit())

    def cleanup():
        teleop.stop()
        executor.shutdown()
        spin_thread.join(timeout=1.0)
        node.shutdown()
        if rclpy.ok():
            rclpy.shutdown()

    app.aboutToQuit.connect(cleanup)
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
