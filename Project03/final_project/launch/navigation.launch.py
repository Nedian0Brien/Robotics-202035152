import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('final_project')
    bringup_dir = get_package_share_directory('nav2_bringup')

    world = LaunchConfiguration('world')
    map_name = LaunchConfiguration('map')
    params = LaunchConfiguration('params')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_dir, 'launch', 'world.launch.py')),
        launch_arguments={'world': world, 'bridge': 'bridge_twist',
                          'x_pose': LaunchConfiguration('x_pose'),
                          'y_pose': LaunchConfiguration('y_pose')}.items()
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_dir, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': PathJoinSubstitution([pkg_dir, 'maps', [map_name, '.yaml']]),
            'params_file': PathJoinSubstitution([pkg_dir, 'config', [params, '.yaml']]),
            'use_sim_time': 'true',
            'autostart': 'true',
        }.items()
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg_dir, 'rviz', 'navigation.rviz')],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='narrow_world'),
        DeclareLaunchArgument('map', default_value='narrow_map'),
        DeclareLaunchArgument('params', default_value='nav2_params'),
        DeclareLaunchArgument('x_pose', default_value='0.0'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),
        sim,
        nav2,
        rviz,
    ])
