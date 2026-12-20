"""仿真联调一键启动: Gazebo 仿真 + 主控 + 可视化(RViz) + 状态 GUI。

所有需要仿真时间的节点通过 config/sim_stack.yaml 统一设置 use_sim_time，
终端无需再传任何参数；可选开关仍保留 launch 参数便于无界面/无显示调试：
  gui:=false     不启动 gzclient
  rviz:=false    不启动 rviz2
  status_gui:=false 不启动 mcu_status_gui
"""

import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """生成启动描述。"""
    sim_share = get_package_share_directory('diff_car_sim')
    viz_share = get_package_share_directory('mcu_visualization')
    main_share = get_package_share_directory('mcu_main_control')

    # 联调覆盖参数 (use_sim_time 等)
    stack_params = os.path.join(sim_share, 'config', 'sim_stack.yaml')
    # 主控自身参数
    main_params = os.path.join(main_share, 'config', 'mcu_main_control.yaml')
    # 可视化辅助节点参数
    viz_params = os.path.join(viz_share, 'config', 'mcu_visualization.yaml')

    # 复用 mcu_visualization 的模型 (含 Gazebo 插件标签)
    robot_description = xacro.process_file(
        os.path.join(viz_share, 'urdf', 'mcu_robot.urdf.xacro')).toxml()

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'),
                         'launch', 'gazebo.launch.py')),
        launch_arguments={
            'world': os.path.join(sim_share, 'world', 'diff_car_sim.world'),
            'params_file': os.path.join(sim_share, 'config',
                                        'gazebo_clock.yaml'),
            'gui': LaunchConfiguration('gui'),
        }.items())

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_description}, stack_params],
        output='screen')

    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'diff_car'],
        output='screen')

    main_control = Node(
        package='mcu_main_control',
        executable='mcu_main_control_node',
        name='mcu_main_control',
        parameters=[main_params, stack_params],
        output='screen')

    viz_node = Node(
        package='mcu_visualization',
        executable='mcu_viz_node',
        name='mcu_viz_node',
        parameters=[viz_params, stack_params],
        output='screen')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(viz_share, 'rviz',
                                      'mcu_visualization.rviz')],
        parameters=[stack_params],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen')

    status_gui = Node(
        package='mcu_status_gui',
        executable='mcu_status_gui',
        name='mcu_status_gui',
        parameters=[stack_params],
        condition=IfCondition(LaunchConfiguration('status_gui')),
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='是否启动 gzclient'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='是否启动 rviz2'),
        DeclareLaunchArgument(
            'status_gui', default_value='true',
            description='是否启动 mcu_status_gui 状态显示 GUI'),
        gazebo,
        robot_state_publisher,
        spawn,
        main_control,
        viz_node,
        rviz,
        status_gui,
    ])
