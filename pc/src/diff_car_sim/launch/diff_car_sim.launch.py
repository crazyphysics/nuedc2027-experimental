"""启动 Gazebo Classic + 生成差速小车模型 (使用 mcu_visualization 的等效模型)。"""

import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """生成启动描述。"""
    package_share = get_package_share_directory('diff_car_sim')
    model_share = get_package_share_directory('mcu_visualization')

    # 复用 mcu_visualization 的模型 (含 Gazebo 插件标签), 在 launch 时展开
    robot_description = xacro.process_file(
        os.path.join(model_share, 'urdf', 'mcu_robot.urdf.xacro')).toxml()

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'),
                         'launch', 'gazebo.launch.py')),
        launch_arguments={
            'world': os.path.join(package_share, 'world',
                                  'diff_car_sim.world'),
            'params_file': os.path.join(package_share, 'config',
                                        'gazebo_clock.yaml'),
            'gui': LaunchConfiguration('gui'),
        }.items())

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='screen')

    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'diff_car'],
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='是否启动 gzclient; false 表示无界面运行'),
        gazebo,
        robot_state_publisher,
        spawn,
    ])
