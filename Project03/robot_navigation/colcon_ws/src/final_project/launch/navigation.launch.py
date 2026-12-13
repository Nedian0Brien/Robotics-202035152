import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

# 지도·BT·RViz 설정·월드는 패키지에 설치하지 않고 이 작업 공간 폴더에서 읽는다(README의 cp 단계 참고)
WS_DIR = os.path.expanduser('~/robot_navigation/colcon_ws')


def generate_launch_description():
    pkg_dir = get_package_share_directory('final_project')
    bringup_dir = get_package_share_directory('nav2_bringup')

    world = LaunchConfiguration('world')
    map_name = LaunchConfiguration('map')
    params = LaunchConfiguration('params')
    bt = LaunchConfiguration('bt')

    # navigate_to_pose가 쓸 BT 파일을 behavior_trees/ 안에서 고름
    # - 기본값은 Nav2 원본과 같은 파일(3번 주행 조건), 4번 시연은 bt:=nav_to
    params_file = RewrittenYaml(
        source_file=PathJoinSubstitution([pkg_dir, 'config', [params, '.yaml']]),
        param_rewrites={'bt_navigator.ros__parameters.default_nav_to_pose_bt_xml':
                        PathJoinSubstitution([WS_DIR, 'behavior_trees', [bt, '.xml']])},
        convert_types=True,
    )

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_dir, 'launch', 'world.launch.py')),
        launch_arguments={'world': world, 'bridge': 'bridge_twist',
                          'x_pose': LaunchConfiguration('x_pose'),
                          'y_pose': LaunchConfiguration('y_pose')}.items()
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_dir, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': PathJoinSubstitution([WS_DIR, 'map', [map_name, '.yaml']]),
            'params_file': params_file,
            'use_sim_time': 'true',
            'autostart': 'true',
        }.items()
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(WS_DIR, 'rviz', 'navigation.rviz')],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='narrow_world'),
        DeclareLaunchArgument('map', default_value='narrow_map'),
        DeclareLaunchArgument('params', default_value='nav2_params'),
        DeclareLaunchArgument('bt', default_value='navigate_to_pose_w_replanning_and_recovery'),
        DeclareLaunchArgument('x_pose', default_value='0.0'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),
        sim,
        nav2,
        rviz,
    ])
