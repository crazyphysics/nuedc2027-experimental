"""启动 mcu_serial_bridge 节点并自动加载 config/mcu_serial_bridge.yaml 参数配置。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """生成启动描述。"""
    # 包共享目录, 用于定位安装后的 yaml 配置文件
    pkg_share = get_package_share_directory('mcu_serial_bridge')
    # 节点参数配置文件路径
    params_file = os.path.join(pkg_share, 'config', 'mcu_serial_bridge.yaml')

    bridge_node = Node(
        package='mcu_serial_bridge',
        executable='mcu_serial_bridge_node',
        name='mcu_serial_bridge',
        output='screen',
        parameters=[params_file],
    )

    return LaunchDescription([bridge_node])
