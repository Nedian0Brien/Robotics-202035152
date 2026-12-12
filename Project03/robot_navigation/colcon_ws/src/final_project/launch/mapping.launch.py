import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

# 지도·BT·RViz 설정·월드는 패키지에 설치하지 않고 이 작업 공간 폴더에서 읽는다(README의 cp 단계 참고)
WS_DIR = os.path.expanduser('~/robot_navigation/colcon_ws')


def generate_launch_description():
    pkg_dir = get_package_share_directory('final_project')
    slam_dir = get_package_share_directory('slam_toolbox')

    # 장애물 회피 노드가 TwistStamped를 발행하므로 stamped 브리지 사용
    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_dir, 'launch', 'world.launch.py')),
        launch_arguments={'world': 'custom_world', 'bridge': 'bridge_stamped',
                          'x_pose': '-2.0', 'y_pose': '-0.5'}.items()
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_dir, 'launch', 'online_async_launch.py')),
        launch_arguments={'use_sim_time': 'true',
                          'slam_params_file': os.path.join(pkg_dir, 'config', 'mapper_params_online_async.yaml')}.items()
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(WS_DIR, 'rviz', 'mapping.rviz')],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    avoider = Node(
        package='final_project',
        executable='simple_yaw_oa_recovery',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([world, slam, rviz, avoider])
