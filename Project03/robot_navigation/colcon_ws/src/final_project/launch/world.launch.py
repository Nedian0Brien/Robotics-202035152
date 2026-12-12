import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

# 지도·BT·RViz 설정·월드는 패키지에 설치하지 않고 이 작업 공간 폴더에서 읽는다(README의 cp 단계 참고)
WS_DIR = os.path.expanduser('~/robot_navigation/colcon_ws')


def generate_launch_description():
    pkg_dir = get_package_share_directory('final_project')
    tb3_launch_dir = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'launch')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    world = LaunchConfiguration('world')
    bridge = LaunchConfiguration('bridge')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    yaw = LaunchConfiguration('yaw')

    world_file = PathJoinSubstitution([WS_DIR, 'src', 'final_project', 'worlds', [world, '.world']])
    bridge_file = PathJoinSubstitution([pkg_dir, 'config', [bridge, '.yaml']])
    gui_file = PathJoinSubstitution([pkg_dir, 'config', ['gz_gui_', world, '.config']])
    model_file = os.path.join(pkg_dir, 'models', 'turtlebot3_burger', 'model.sdf')

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r -s -v2 ', world_file], 'on_exit_shutdown': 'true'}.items()
    )

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-g -v2 --gui-config ', gui_file], 'on_exit_shutdown': 'true'}.items()
    )

    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(tb3_launch_dir, 'robot_state_publisher.launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', 'burger', '-file', model_file,
                   '-x', x_pose, '-y', y_pose, '-z', '0.01', '-Y', yaw],
        output='screen',
    )

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['--ros-args', '-p', ['config_file:=', bridge_file]],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='narrow_world'),
        DeclareLaunchArgument('bridge', default_value='bridge_twist'),
        DeclareLaunchArgument('x_pose', default_value='0.0'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                                  os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'models')),
        gzserver,
        gzclient,
        robot_state_publisher,
        spawn_robot,
        gz_bridge,
    ])
