import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # 패키지에 설치된 PCB 로봇 URDF
    urdf_path = os.path.join(
        get_package_share_directory('final_project'),
        'urdf',
        'pcb_robot.urdf')

    # URDF 전체 텍스트를 robot_description 파라미터로 넘김
    # - robot_state_publisher가 URDF의 fixed joint를 /tf_static으로 방송
    # - 실물 로봇이므로 use_sim_time은 쓰지 않음
    with open(urdf_path, 'r') as infp:
        robot_desc = infp.read()

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='pcb_robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_desc}],
        ),
    ])
