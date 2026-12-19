"""启动下位机主控节点并加载 config/mcu_main_control.yaml 参数配置。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """生成启动描述。"""
    pkg_share = get_package_share_directory('mcu_main_control')
    params_file = os.path.join(pkg_share, 'config',
                               'mcu_main_control.yaml')

    return LaunchDescription([
        Node(
            package='mcu_main_control',
            executable='mcu_main_control_node',
            name='mcu_main_control',
            output='screen',
            parameters=[params_file],
        ),
    ])
