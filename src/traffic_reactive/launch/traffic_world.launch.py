"""Bring-up satu perintah: Gazebo Harmonic + world kustom + robot + bridge + semua node.

Contoh:
  ros2 launch traffic_reactive traffic_world.launch.py
  ros2 launch traffic_reactive traffic_world.launch.py arrow:=right debug_view:=true
  ros2 launch traffic_reactive traffic_world.launch.py gui:=false use_safety:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

WORLD_NAME = 'traffic_t_junction'   # harus sama dengan <world name="..."> di file world


def generate_launch_description():
    pkg = get_package_share_directory('traffic_reactive')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    world = os.path.join(pkg, 'worlds', 'traffic_t_junction.world')
    robot_sdf = os.path.join(pkg, 'models', 'marin_bot', 'model.sdf')
    params = os.path.join(pkg, 'config', 'params.yaml')
    bridge_cfg = os.path.join(pkg, 'config', 'bridge.yaml')

    arrow = LaunchConfiguration('arrow')
    gui = LaunchConfiguration('gui')
    use_safety = LaunchConfiguration('use_safety')
    debug_view = LaunchConfiguration('debug_view')
    sim_time = {'use_sim_time': True}

    args = [
        DeclareLaunchArgument('arrow', default_value='left',
                              description='Arah panah di persimpangan T: left / right'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Tampilkan GUI Gazebo (false = headless)'),
        DeclareLaunchArgument('use_safety', default_value='true',
                              description='Jalankan safety_node (rem darurat LiDAR)'),
        DeclareLaunchArgument('debug_view', default_value='false',
                              description='Buka rqt_image_view untuk /traffic/debug_image'),
    ]

    # -r: langsung jalan. gui:=false -> server saja (-s) + render sensor tanpa layar.
    headless_flags = PythonExpression(
        ["'' if '", gui, "'.lower() == 'true' else ' -s --headless-rendering'"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': ['-r -v 1 ', world, headless_flags],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    spawn_robot = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-world', WORLD_NAME, '-name', 'marin_bot', '-file', robot_sdf,
                   '-x', '0.0', '-y', '-0.8', '-z', '0.01', '-Y', '1.5708'],
    )

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
        output='screen', parameters=[{'config_file': bridge_cfg}],
    )

    light_controller = Node(
        package='traffic_reactive', executable='traffic_light_controller',
        name='traffic_light_controller', output='screen',
        parameters=[params, sim_time, {'arrow_direction': arrow, 'world_name': WORLD_NAME}],
    )
    perception = Node(
        package='traffic_reactive', executable='perception_node',
        name='perception_node', output='screen', parameters=[params, sim_time],
    )
    behavior = Node(
        package='traffic_reactive', executable='behavior_node',
        name='behavior_node', output='screen', parameters=[params, sim_time],
    )
    safety = Node(
        package='traffic_reactive', executable='safety_node',
        name='safety_node', output='screen', parameters=[params, sim_time],
        condition=IfCondition(use_safety),
    )
    viewer = Node(
        package='rqt_image_view', executable='rqt_image_view',
        arguments=['/traffic/debug_image'], condition=IfCondition(debug_view),
    )

    # Node logika dijalankan sedikit setelah Gazebo hidup agar /clock sudah ada.
    nodes = TimerAction(period=3.0, actions=[light_controller, perception, behavior,
                                             safety, viewer])

    return LaunchDescription(args + [gazebo, bridge, spawn_robot, nodes])
