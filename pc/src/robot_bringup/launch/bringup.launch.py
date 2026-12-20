"""整车总启动 launch: 按 config/bringup.yaml 的 mode 选择仿真或真机。

sim  -> Gazebo 仿真 + robot_state_publisher + spawn_entity + mcu_main_control
        + mcu_viz_node + rviz2 + mcu_status_gui (全部 use_sim_time=true)
real -> robot_state_publisher + mcu_serial_bridge + mcu_main_control
        + mcu_viz_node + rviz2 + mcu_status_gui (全部 use_sim_time=false)

所有开关和参数覆盖都来自 bringup.yaml, 终端无需传参。
"""

import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    """生成启动描述。"""
    bringup_share = get_package_share_directory('robot_bringup')
    config_path = os.path.join(bringup_share, 'config', 'bringup.yaml')
    with open(config_path, encoding='utf-8') as file:
        config = yaml.safe_load(file)['bringup']

    mode = str(config.get('mode', 'sim')).strip().lower()
    if mode not in ('sim', 'real'):
        raise RuntimeError(f'bringup.yaml: mode 必须为 sim 或 real, 当前为 {mode}')
    is_sim = (mode == 'sim')
    use_rviz = bool(config.get('use_rviz', True))
    use_status_gui = bool(config.get('use_status_gui', True))
    gazebo_gui = bool(config.get('gazebo_gui', True))
    mode_overrides = config.get(mode) or {}

    sim_share = get_package_share_directory('diff_car_sim')
    viz_share = get_package_share_directory('mcu_visualization')
    main_share = get_package_share_directory('mcu_main_control')
    bridge_share = get_package_share_directory('mcu_serial_bridge')

    # 复用 mcu_visualization 的模型 (含 Gazebo 插件标签)
    robot_description = xacro.process_file(
        os.path.join(viz_share, 'urdf', 'mcu_robot.urdf.xacro')).toxml()

    # 公共节点: 统一注入 use_sim_time
    time_param = {'use_sim_time': is_sim}

    actions = []

    # ---- 仿真专用: Gazebo + spawn ----
    if is_sim:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('gazebo_ros'),
                             'launch', 'gazebo.launch.py')),
            launch_arguments={
                'world': os.path.join(sim_share, 'world',
                                      'diff_car_sim.world'),
                'params_file': os.path.join(sim_share, 'config',
                                            'gazebo_clock.yaml'),
                'gui': 'true' if gazebo_gui else 'false',
            }.items()))
        actions.append(Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=['-topic', 'robot_description', '-entity', 'diff_car'],
            output='screen'))

    # ---- 公共: 机器人模型 ----
    actions.append(Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_description}, time_param],
        output='screen'))

    # ---- 真机专用: 串口桥接 ----
    if not is_sim:
        bridge_params = [
            os.path.join(bridge_share, 'config',
                         'mcu_serial_bridge.yaml'),
            time_param,
        ]
        # bringup.yaml real 段显式给出 port 时才覆盖桥接节点参数
        if 'port' in mode_overrides:
            bridge_params.append({'port': str(mode_overrides['port'])})
        actions.append(Node(
            package='mcu_serial_bridge',
            executable='mcu_serial_bridge_node',
            name='mcu_serial_bridge',
            parameters=bridge_params,
            output='screen'))

    # ---- 公共: 主控 (按模式覆盖少量启动参数, 其余来自其自身 yaml) ----
    main_override = dict(time_param)
    for key in ('publish_cmd_vel', 'target_speed', 'path_file'):
        if key in mode_overrides:
            main_override[key] = mode_overrides[key]
    actions.append(Node(
        package='mcu_main_control',
        executable='mcu_main_control_node',
        name='mcu_main_control',
        parameters=[
            os.path.join(main_share, 'config', 'mcu_main_control.yaml'),
            main_override,
        ],
        output='screen'))

    # ---- 公共: 可视化辅助节点 + RViz + 状态 GUI ----
    actions.append(Node(
        package='mcu_visualization',
        executable='mcu_viz_node',
        name='mcu_viz_node',
        parameters=[
            os.path.join(viz_share, 'config', 'mcu_visualization.yaml'),
            time_param,
        ],
        output='screen'))

    if use_rviz:
        actions.append(Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', os.path.join(viz_share, 'rviz',
                                          'mcu_visualization.rviz')],
            parameters=[time_param],
            output='screen'))

    if use_status_gui:
        actions.append(Node(
            package='mcu_status_gui',
            executable='mcu_status_gui',
            name='mcu_status_gui',
            parameters=[time_param],
            output='screen'))

    return LaunchDescription(actions)
