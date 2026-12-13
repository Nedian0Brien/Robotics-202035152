import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from nav2_common.launch import RewrittenYaml


# 지도·BT는 패키지에 설치하지 않고 이 작업 공간 폴더에서 읽는다(README의 cp 단계 참고)
WS_DIR = os.path.expanduser('~/robot_navigation/colcon_ws')


def generate_launch_description():
    pkg_dir = get_package_share_directory('final_project')
    bringup_dir = get_package_share_directory('nav2_bringup')

    map_name = LaunchConfiguration('map')
    slam = LaunchConfiguration('slam')
    bt = LaunchConfiguration('bt')

    # BT 선택
    # - 지도 주행(AMCL): 프로젝트 #2에서 고친 nav_to.xml
    #   (위치를 잃으면 AMCL의 reinitialize_global_localization 서비스를 부르는 복구가 들어 있음)
    # - 맵핑(slam:=True): AMCL이 없어 nav_to.xml을 불러오지 못하므로 Nav2 기본 BT 사용
    # - bt:=<이름>을 주면 그 BT를 그대로 사용
    bt_name = PythonExpression([
        "'", bt, "' if '", bt, "' else ",
        "('navigate_to_pose_w_replanning_and_recovery' if '", slam,
        "'.lower() == 'true' else 'nav_to')",
    ])

    # 시뮬레이션과 같은 nav2_params.yaml을 쓰되 실물 PCB 로봇에 맞는 값만 덮어씀
    # - robot_radius: PCB 20 x 11.15 cm, 바퀴 좌우 간격 14.5 cm -> 외접원 약 0.13 m
    # - 속도 한계: 펌웨어 MAX_LINEAR 0.30 m/s 안에서 여유를 둔 값
    #   (MPPI가 이 한계 안에서만 명령을 내므로 velocity_smoother 값은 시뮬레이션 그대로 둠)
    params_file = RewrittenYaml(
        source_file=os.path.join(pkg_dir, 'config', 'nav2_params.yaml'),
        param_rewrites={
            'robot_radius': '0.13',
            'inflation_radius': '0.40',
            'vx_max': '0.22',
            'vx_min': '-0.12',
            'wz_max': '1.0',
            'laser_max_range': '12.0',
            # 실물은 회전이 느려 10초에 0.5m를 못 채우고 진행 실패가 반복되므로 진행 기준을 낮춤
            'required_movement_radius': '0.15',
            'movement_time_allowance': '15.0',
            'bt_navigator.ros__parameters.default_nav_to_pose_bt_xml':
                PathJoinSubstitution([WS_DIR, 'behavior_trees', [bt_name, '.xml']]),
        },
        convert_types=True,
    )

    # Nav2 bringup: slam:=False면 저장한 지도 + AMCL, slam:=True면 slam_toolbox로 맵핑
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_dir, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': PathJoinSubstitution([WS_DIR, 'map', [map_name, '.yaml']]),
            'params_file': params_file,
            'slam': slam,
            'use_sim_time': 'false',
            'autostart': 'true',
        }.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='final_map'),
        DeclareLaunchArgument('slam', default_value='False'),
        DeclareLaunchArgument('bt', default_value=''),
        nav2,
    ])
