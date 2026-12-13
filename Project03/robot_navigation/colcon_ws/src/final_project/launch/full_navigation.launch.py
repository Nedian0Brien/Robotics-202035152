import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import AndSubstitution, EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node


# RViz 설정은 패키지에 설치하지 않고 이 작업 공간 폴더에서 읽는다(README의 cp 단계 참고)
WS_DIR = os.path.expanduser('~/robot_navigation/colcon_ws')


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory('final_project'), 'launch')

    # 1) micro-ROS Agent: ESP32와 ROS 2를 잇는 다리
    #    - ESP32가 /scan, /odom을 보내고 /cmd_vel을 받음
    #    - transport:=serial이면 USB 시리얼(921600bps), udp면 Wi-Fi UDP 8888. 펌웨어 빌드와 맞춰야 함
    def agent_if(transport):
        return IfCondition(AndSubstitution(
            LaunchConfiguration('agent'),
            EqualsSubstitution(LaunchConfiguration('transport'), transport)))

    agent_serial = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        arguments=['serial', '--dev', LaunchConfiguration('device'), '-b', '921600'],
        output='screen',
        condition=agent_if('serial'),
    )
    agent_udp = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        arguments=['udp4', '--port', '8888'],
        output='screen',
        condition=agent_if('udp'),
    )

    # 2) URDF -> static TF (base_footprint -> base_link -> base_scan 등)
    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'pcb_robot_state_publisher.launch.py'))
    )

    # 3) /odom -> dynamic TF (odom -> base_footprint)
    odom_tf = Node(
        package='final_project',
        executable='odom_dynamic_tf',
        output='screen',
    )

    # 4) Nav2 (AMCL + 저장한 지도, 또는 slam:=True로 맵핑)
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'nav_bringup_final.launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'slam': LaunchConfiguration('slam'),
            'bt': LaunchConfiguration('bt'),
        }.items()
    )

    # 5) 폰 앱(PhoneNav) 연결: 같은 Wi-Fi(폰 핫스팟)의 폰에 지도·스캔·위치를 보내고,
    #    폰에서 찍은 목표를 Nav2에 넘김. slam:=True일 때는 폰에서 탐색 모드도 쓸 수 있음
    phone = Node(
        package='final_project',
        executable='phone_bridge',
        output='screen',
        condition=IfCondition(LaunchConfiguration('phone')),
    )

    # 6) RViz
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(WS_DIR, 'rviz', 'final_config.rviz')],
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='final_map'),
        DeclareLaunchArgument('slam', default_value='False'),
        DeclareLaunchArgument('bt', default_value=''),
        DeclareLaunchArgument('agent', default_value='true'),
        DeclareLaunchArgument('transport', default_value='serial'),
        DeclareLaunchArgument('device', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('phone', default_value='false'),
        agent_serial,
        agent_udp,
        robot_state_publisher,
        odom_tf,
        nav2,
        phone,
        rviz,
    ])
