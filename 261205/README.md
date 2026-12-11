# 261205 실습 기술문서
- 일시: 2026-12-05(토), 로보틱스AI 수업 7강
- 작성자: 202035152 박민재

## 1. 수행 과정
> SLAM Toolbox로 지도를 작성하고, 저장한 지도 위에서 AMCL 위치 추정 결과를 RViz로 확인했습니다. LiDAR 노이즈와 IMU를 설정하고 EKF로 Encoder·IMU를 융합한 뒤, 커스텀 World와 설정 파일을 패키지 안에서 관리하도록 구성했습니다.

### 진행 내용
1. Occupancy Grid Map, SLAM Cycle, Frontend·Backend, Loop Closure 학습
2. 5_slam 패키지로 SLAM Toolbox 지도 작성과 지도 저장
3. RViz에 Map, ParticleCloud, PoseWithCovariance를 추가해 AMCL 위치 추정 확인
4. TurtleBot3 모델의 LiDAR 노이즈 수정 후 SLAM 지도 확인
5. 6_gazebo 패키지로 커스텀 World 실행
6. Sensor Fusion, KF와 EKF, EKF와 AMCL의 관계 학습
7. 7_sensor_fusion 패키지로 IMU 추가, EKF 노드 실행
8. 8_custom_config 패키지로 모델·브리지·SLAM·EKF 설정 파일을 패키지 안에서 관리

## 2. 이론적 배경

### 2.1 Occupancy Grid Map
- 지도를 grid로 나눠 각 칸(cell)의 점유 상태를 정의
  - Free: 빈 공간
  - Occupied: 장애물
  - Unknown: 미관측, 데이터 부족
- 현실의 거리(m)를 지도의 픽셀 단위로 표현

### 2.2 Occupancy 계산
- 각 cell의 occupancy를 0(free)~1(occupied) 사이 확률로 계산
- Bayesian Filter로 관측마다 점유 확률 갱신
  - 사전 점유 확률 0.5로 시작
  - LiDAR가 반사된(hit) cell → 점유 확률 상승
  - 레이저가 통과한 cell → 점유 확률 하락
  - 이번 관측의 사후 확률 → 다음 관측의 사전 확률

### 2.3 Occupancy 데이터 관리
- 확률값 보존(0~1)
  - 원본 정보를 직관적으로 보존
  - 고정밀도 실수의 데이터 부담, Underflow 위험
- Log Space 변환
  - Underflow 방지, 작은 확률을 안정적으로 표현
- 정수형 Scaling(0~100)
  - 메모리 절감, 연산 단순화
  - 정밀도 손실
- Trinary 표현(0 / 100 / -1)
  - 고속 판별, 센서 노이즈 제거 가능
  - 정보 유실로 분석·디버깅 불가능

### 2.4 Map 파일 형식
- map.pgm: grayscale 지도 이미지
- map.yaml: 지도 설명서
  - image, mode, resolution, origin, negate, occupied_thresh, free_thresh

### 2.5 SLAM Cycle
- 시뮬레이션 전제
  - Kidnapped Robot Problem은 다루지 않음
  - 이동의 연속성
  - 초기 위치와 방향을 아는 상태에서 시작
- Prediction & Update Cycle
  1. LiDAR, Encoder, IMU로 Odometry 측정
  2. Pose Prediction: 이전 Pose에 이동량 반영
  3. Scan-to-Map Optimization: 현재 scan과 기존 지도가 가장 잘 겹치는 Pose 탐색
  4. Pose Update: 위치 보정 후 보정된 위치에 새 scan을 지도에 반영
- Prediction은 높은 주기, Scan-to-Map 보정은 최적화 연산 때문에 낮은 주기로 실행

### 2.6 SLAM 실패 원인
- 대칭 구조: 다른 장소의 scan이 비슷해 잘못된 위치로 수렴
  - 해결법: 랜드마크 배치, 초기 위치 설정
- 고속 주행(linear velocity), 고속 회전(angular velocity)
- LiDAR, IMU 등 센서 오차
- Encoder의 Odometry 노이즈

### 2.7 Frontend / Backend
- Frontend
  - 센서 처리와 그래프 구축
  - LiDAR·GNSS로 로봇 위치, IMU로 Pose, LiDAR로 랜드마크 위치, Encoder로 Odometry 추정
  - Scan Matching, ICP, NDT(Normal Distribution Transform)
- Backend
  - 그래프 최적화
  - Loop Closure로 왜곡된 지도를 정상 지도로 보정
- Robot Factor Graph
  - SLAM의 Localization과 Optimization 문제를 그래프로 표현하고 푸는 수학 모델
  - State(Node): Robot Pose, Landmark
  - Factor(Edge): Motion, Observation

### 2.8 Loop Closure
- 한 바퀴 돌아 이전에 방문한 장소로 돌아왔을 때, Odometry 누적 오차로 시작 위치와 도착 위치가 어긋나는 문제
- 이전 방문 장소임을 인식하면 현재 Pose와 과거 Pose 사이에 제약 추가
- 그래프 전체를 다시 최적화해 누적 오차와 지도 왜곡 보정

### 2.9 Sensor Fusion
- 센서 데이터는 관측값이며 ground truth와 다름
- 센서별 역할과 특징
  - LiDAR: 주변 구조 파악, 정확한 거리, 누적 위치 없음
  - Odometry: 이동 추적, 부드러운 tracking, drift 발생
  - IMU: 순간 변화, 빠른 반응, bias 존재
- 목적
  - 각 센서의 약점을 서로 보완
  - 믿을 수 있는 정보만 가중 평균해 Best Estimate Pose 추정

### 2.10 Extended Kalman Filter
- KF: 선형·가우시안 추정 방식, 위치를 x = vt 같은 선형식으로 계산
- 실제 로봇의 이동은 방향 θ에 따라 cos θ, sin θ가 들어가는 비선형 모델
- EKF: 비선형 모델을 미분해 선형화한 뒤 칼만 필터 공식 적용

```text
x(t) = x(t-1) + v·t·cos(θ)
y(t) = y(t-1) + v·t·sin(θ)
```

### 2.11 EKF와 AMCL의 관계
- EKF
  - 높은 주기로 실행
  - Encoder·IMU의 미세한 변화를 실시간 반영
- AMCL
  - 낮은 주기로 실행
  - LiDAR 데이터를 지도와 대조하는 대규모 연산, CPU 부담
- EKF가 연속적인 이동을 빠르게 추적하고, AMCL이 지도 기준으로 누적 오차 보정

## 3. 실습

### 3.1 SLAM 지도 작성 (5_slam)
- SLAM Toolbox의 online async 모드로 지도 작성
- launch 파일 하나로 TurtleBot3 World, SLAM Toolbox, RViz, 장애물 회피 주행 노드(3_lidar 패키지의 simple_yaw_oa_back)를 함께 실행
- 작성한 지도는 nav2_map_server의 map_saver_cli로 pgm·yaml 파일로 저장

my_slam.launch.py

```python
import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():

    # 1. Burger 모델
    set_model = SetEnvironmentVariable(
        name='TURTLEBOT3_MODEL',
        value='burger'
    )

    # 2. Turtlebot3 Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('turtlebot3_gazebo'),
                'launch',
                'turtlebot3_world.launch.py'
            ])
        )
    )

    # 3. SLAM Toolbox
    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('slam_toolbox'),
                'launch',
                'online_async_launch.py'
            ])
        )
    )

    # 4. RViz2 실행 (config 포함)
    rviz = ExecuteProcess(
        cmd=[
            'rviz2',
            '-d',
            os.path.expanduser('~/.rviz2/02.rviz')
        ],
        output='screen'
    )

    # 5. 로봇 주행 노드 실행
    navigate = ExecuteProcess(
        cmd=[
            'gnome-terminal', '--', 'bash', '-c',
            'source ~/robot_navigation/colcon_ws/install/setup.bash; '
            'ros2 run 3_lidar simple_yaw_oa_back; '
            'exec bash'
        ],
        output='screen'
    )

    return LaunchDescription([
        set_model,
        gazebo,
        slam_toolbox,
        rviz,
        navigate,
    ])
```

random_motion.py
- 0.2초마다 일정한 선속도와 무작위 각속도를 /cmd_vel에 발행해 지도 작성 중 로봇을 움직이는 노드

```python
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
import random

class RandomMotion(Node):
    def __init__(self):
        super().__init__('random_motion')
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.timer = self.create_timer(0.2, self.update)

    def update(self):
        msg = TwistStamped()

        msg.twist.linear.x = 0.3
        msg.twist.angular.z = random.uniform(-2.5, 1.8)

        self.pub.publish(msg)

def main():
    rclpy.init()
    node = RandomMotion()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

### 3.2 AMCL 위치 추정 확인
- 저장한 지도 위에서 AMCL 위치 추정 결과를 RViz에 표시
- Map: /map 토픽, Durability Policy를 Transient Local로 설정
  - 지도는 한 번만 발행되므로, 퍼블리셔가 마지막 데이터를 보관했다가 늦게 구독한 RViz에도 전달하도록 설정
- ParticleCloud: /particle_cloud 토픽
- PoseWithCovariance: /amcl_pose 토픽

![Map 토픽 설정](pictures/map_topic.png)

![ParticleCloud, PoseWithCovariance 토픽 설정](pictures/PC_PWC_topic.png)

![AMCL 위치 추정 결과](pictures/02.rviz.png)

#### 결과
- 2D Pose Estimate로 초기 위치를 지정하기 전에는 map 좌표계가 없어 RobotModel이 Error 상태로 표시
- 초기 위치 지정 후 로봇 주변에 공분산 타원(위치 불확실성)과 부채꼴(방향 불확실성), 추정 Pose 화살표 표시

### 3.3 LiDAR 노이즈 수정
- /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf를 백업한 뒤 LiDAR 센서의 noise stddev를 0.01로 수정

![model.sdf 수정](pictures/model.sdf.png)

```xml
          <noise>
            <type>gaussian</type>
            <mean>0.0</mean>
            <stddev>0.01</stddev>
          </noise>
```

![LiDAR 노이즈 0.01 SLAM 결과](pictures/lidar_0.01.png)

#### 결과
- 벽 경계가 한 줄로 이어지지 않고 점들이 넓게 흩어진 지도 작성

### 3.4 커스텀 World (6_gazebo)
- turtlebot3_dqn_world 위에 상자 1개, 벽 4개, 원기둥 3개를 배치한 custom_world.world 작성
- TurtleBot3의 world launch 파일을 복사해 World 파일 경로만 6_gazebo 패키지의 custom_world.world로 변경

```python
    world = os.path.join(
        get_package_share_directory('6_gazebo'),
        'worlds',
        'custom_world.world'
    )
```

![커스텀 World](pictures/custom_world.png)

### 3.5 센서 융합 (7_sensor_fusion)
- model.sdf의 IMU 센서에 gz_frame_id와 IMU 플러그인 추가
- robot_localization 패키지의 ekf.yaml을 패키지 config 폴더로 복사해 수정

![ekf.yaml 복사](pictures/ekf.yaml.png)

- Gazebo DiffDrive 플러그인의 odom TF 발행 차단
  - model.sdf에 publish_odom_tf false 추가, 브리지 yaml의 tf 항목 주석 처리
  - EKF가 odom → base_footprint TF를 발행하므로 같은 TF의 중복 발행 제거

ekf.yaml
- 바퀴 Encoder의 /odom에서 x, y 위치와 x, y 선속도 사용
- IMU의 /imu에서 z축 각속도(yaw 회전 속도)와 x축 선가속도 사용

```yaml
ekf_filter_node:
  ros__parameters:
    # 1. 시스템 기본 주기 설정
    frequency: 30.0
    sensor_timeout: 0.1
    two_d_mode: true

    # 2. 좌표계(TF) 설정
    map_frame: map
    odom_frame: odom
    base_link_frame: base_footprint
    world_frame: odom
    publish_tf: true

    # 3. [입력 1] 바퀴 엔코더 오돔 설정
    odom0: /odom
    odom0_config: [true,  true,  false,  # 위치 (X, Y 사용 / Z 무시)
                   false, false, false,  # Roll, Pitch, Yaw 미사용 (IMU에게 맡김)
                   true,  true,  false,  # 선속도 (X, Y 속도 사용)
                   false, false, false,  # 각속도 (무시)
                   false, false, false]  # 선가속도 (무시)
    odom0_queue_size: 10

    # 4. [입력 2] IMU 센서 설정
    imu0: /imu
    imu0_config: [false, false, false,  # 위치 (IMU는 위치 측정 불가)
                  false, false, false,  # Roll, Pitch, Yaw (절대 각도 대신 회전 속도 사용)
                  false, false, false,  # 선속도 (측정 불가)
                  false, false, true,   # Z축 각속도 (Yaw 회전속도 감지)
                  true,  false, false]  # X축 선가속도 (멈춤/감속 감지)
    imu0_queue_size: 10
    imu0_remove_gravitational_acceleration: true # 중력 가속도 성분 제거

    # 5. 제어 명령(cmd_vel) 피드백 비활성화
    use_control: false
```

sensor_fusion_slam.launch.py
- 5_slam의 launch 파일에 robot_localization의 ekf_node 추가

```python
    # [추가] EKF 센서 융합 노드
    from launch_ros.actions import Node
    
    ekf_config_path = PathJoinSubstitution([
    FindPackageShare('7_sensor_fusion'),
        'config',
        'ekf.yaml'
    ])

    robot_localization_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config_path],
    )
```

```python
    return LaunchDescription([
        set_model,
        gazebo,
        robot_localization_node,
        slam_toolbox,
        rviz,
        navigate,
    ])
```

### 3.6 설정 파일 관리 (8_custom_config)
- /opt 원본을 직접 수정하는 대신, 수정할 파일을 패키지에 복사해 패키지 안에서 관리
  - models/turtlebot3_burger: TurtleBot3 모델
  - launch/my_world_edit.launch.py, spawn_my_bugger.launch.py: 커스텀 World와 로봇 생성
  - launch/online_async_custom.launch.py, config/mapper_params_online_async.yaml: SLAM Toolbox
  - config/ekf.yaml, turtlebot3_burger_bridge.yaml
- 복사한 launch 파일 안의 경로를 8_custom_config 패키지 경로로 변경
- setup.py의 data_files에 glob으로 launch, config, models 폴더 전체 등록

spawn_my_bugger.launch.py

```python
    urdf_path = os.path.join(
        get_package_share_directory('8_custom_config'),
        'models',
        model_folder,
        'model.sdf'
    )
```

online_async_custom.launch.py

```python
    declare_slam_params_file_cmd = DeclareLaunchArgument(
        'slam_params_file',
        default_value=os.path.join(get_package_share_directory("8_custom_config"),
                                   'config', 'mapper_params_online_async.yaml'),
        description='Full path to the ROS2 parameters file to use for the slam_toolbox node')
```

mapper_params_online_async.yaml
- LiDAR Scan Matching 강화: scan을 처리하는 최소 시간 간격, 최소 이동 거리, 최소 회전 각도를 줄여 보정 주기 단축

```yaml
    minimum_time_interval: 0.1     # 0.5 -> 0.1
    minimum_travel_distance: 0.05  # 0.5 -> 0.05
    minimum_travel_heading: 0.05   # 0.5 -> 0.05
```

setup.py

```python
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/models/turtlebot3_burger', glob('models/turtlebot3_burger/*'))
```

custom_slam.launch.py
- 5_slam의 launch 파일에서 World와 SLAM Toolbox를 8_custom_config의 launch 파일로 교체

```python
    # 2. Turtlebot3 Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('8_custom_config'),
                'launch',
                'my_world_edit.launch.py'
            ])
        )
    )

    # 3. SLAM Toolbox
    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('8_custom_config'),
                'launch',
                'online_async_custom.launch.py'
            ])
        )
    )
```

## 4. 실행 방법

```bash
# 261205의 4개 패키지를 colcon_ws/src에 두고 빌드
cd ~/robot_navigation/colcon_ws
colcon build --symlink-install
source install/setup.bash

# SLAM 지도 작성 (3_lidar 패키지와 ~/.rviz2/02.rviz 필요)
ros2 launch 5_slam my_slam.launch.py
ros2 run 5_slam random_motion

# 지도 저장
ros2 run nav2_map_server map_saver_cli -f ~/robot_navigation/maps/MAP_NAME

# 커스텀 World
ros2 launch 6_gazebo my_world.launch.py

# EKF 센서 융합 + SLAM
ros2 launch 7_sensor_fusion sensor_fusion_slam.launch.py

# 패키지 설정 파일로 커스텀 World + SLAM
ros2 launch 8_custom_config custom_slam.launch.py
```

## 5. 필수 의존성
- ROS2 Jazzy, Python 3
- Gazebo, TurtleBot3 시뮬레이션 패키지(turtlebot3_gazebo), ros_gz_sim, ros_gz_bridge
- slam_toolbox, nav2_map_server
- robot_localization
- RViz2
- 3_lidar 패키지(simple_yaw_oa_back 노드)
- 8_custom_config는 6_gazebo의 custom_world.world 사용

## 6. 파일 구조

```
261205/
├── README.md
├── pictures/
├── 5_slam/
│   ├── 5_slam/random_motion.py
│   ├── launch/my_slam.launch.py
│   ├── package.xml
│   └── setup.py
├── 6_gazebo/
│   ├── launch/my_world.launch.py
│   ├── worlds/custom_world.world
│   ├── package.xml
│   └── setup.py
├── 7_sensor_fusion/
│   ├── config/ekf.yaml
│   ├── launch/sensor_fusion_slam.launch.py
│   ├── package.xml
│   └── setup.py
└── 8_custom_config/
    ├── config/
    │   ├── ekf.yaml
    │   ├── mapper_params_online_async.yaml
    │   └── turtlebot3_burger_bridge.yaml
    ├── launch/
    │   ├── custom_slam.launch.py
    │   ├── my_world_edit.launch.py
    │   ├── online_async_custom.launch.py
    │   └── spawn_my_bugger.launch.py
    ├── models/turtlebot3_burger/
    ├── package.xml
    └── setup.py
```
