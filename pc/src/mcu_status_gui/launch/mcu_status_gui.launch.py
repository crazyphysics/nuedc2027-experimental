"""启动下位机状态显示与速度控制 GUI。"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """生成启动描述。"""
    return LaunchDescription([
        Node(package='mcu_status_gui', executable='mcu_status_gui',
             name='mcu_status_gui', output='screen'),
    ])
