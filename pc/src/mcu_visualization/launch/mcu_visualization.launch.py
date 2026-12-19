"""启动下位机可视化: robot_state_publisher + mcu_viz_node + rviz2。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """生成启动描述。"""
    pkg_share = get_package_share_directory('mcu_visualization')
    xacro_file = os.path.join(pkg_share, 'urdf', 'mcu_robot.urdf.xacro')
    params_file = os.path.join(pkg_share, 'config',
                               'mcu_visualization.yaml')
    rviz_file = os.path.join(pkg_share, 'rviz',
                             'mcu_visualization.rviz')

    # 用 xacro 展开 URDF 作为 robot_description
    robot_description = ParameterValue(Command(['xacro ', xacro_file]),
                                       value_type=str)

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen',
        ),
        Node(
            package='mcu_visualization',
            executable='mcu_viz_node',
            name='mcu_viz_node',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_file],
            output='screen',
        ),
    ])
