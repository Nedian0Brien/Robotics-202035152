# 최종 프로젝트 로봇 자율주행: 고수준 판단과 저수준 제어
- 팀: 202035152 박민재, 202138150 홍사훈
- 작성자: 202035152 박민재

> 수업에서 배운 장애물 회피, SLAM, Nav2 자율주행, Behavior Tree를 하나의 패키지(final_project)로 묶고, Gazebo에서 검증한 자율주행 파이프라인을 ESP32 기반 PCB 로봇에 연결했습니다. Gazebo가 만들던 /scan, /odom, TF를 ESP32 펌웨어와 PC 노드가 대신 만들도록 설계해, 시뮬레이션에서 쓰던 Nav2를 실제 로봇에서 그대로 실행했습니다.

<p align="center"><img src="docs/images/robot.jpg" width="45%"></p>

## 1. 실행 방법

### 1.1 저장소 받기와 파일 배치
패키지는 수업 작업 공간인 ~/robot_navigation/colcon_ws/src 아래에 둡니다. 지도, BT, RViz 설정은 패키지에 설치하지 않고, 런치 파일이 ~/robot_navigation/colcon_ws 아래의 map, behavior_trees, rviz 폴더에서 직접 읽습니다. Gazebo 월드 파일도 setup.py에 넣지 않았고, 런치 파일이 작업 공간의 src/final_project/worlds에서 읽습니다.

```bash
git clone https://github.com/Nedian0Brien/Robotics-202035152.git ~/Robotics-202035152
```

```bash
P=~/Robotics-202035152/Project03/robot_navigation
mkdir -p ~/robot_navigation/colcon_ws/src ~/robot_navigation/firmware ~/robot_navigation/scripts
cp -r $P/colcon_ws/src/final_project ~/robot_navigation/colcon_ws/src/
cp -r $P/colcon_ws/map $P/colcon_ws/behavior_trees $P/colcon_ws/rviz ~/robot_navigation/colcon_ws/
cp -r $P/firmware/esp32 ~/robot_navigation/firmware/
cp $P/scripts/* ~/robot_navigation/scripts/
```

```bash
cd ~/robot_navigation/colcon_ws
colcon build --packages-select final_project
source install/setup.bash
```

복사를 마치면 작업 공간에 다음 파일이 놓입니다.

```text
~/robot_navigation/colcon_ws/
├── behavior_trees/
│   ├── nav_to.xml                                        수정한 BT (지도 주행 기본값)
│   └── navigate_to_pose_w_replanning_and_recovery.xml    Nav2 원본 BT (맵핑 기본값, 비교용)
├── map/
│   ├── custom_map.pgm, custom_map.yaml
│   ├── narrow_map.pgm, narrow_map.yaml
│   └── final_map.pgm, final_map.yaml                    실제 로봇으로 그린 지도
└── rviz/
    ├── final_config.rviz                                 실제 로봇용
    ├── mapping.rviz                                      시뮬레이션 맵핑용
    └── navigation.rviz                                   시뮬레이션 자율주행용
```

### 1.2 시뮬레이션
custom_world 맵핑은 갇힘 탈출 FSM 노드가 로봇을 움직이고 SLAM Toolbox가 지도를 그립니다.

```bash
ros2 launch final_project mapping.launch.py
```

narrow_world 자율주행은 저장한 narrow_map과 AMCL로 위치를 추정합니다. RViz의 Nav2 Goal로 네 방에 차례로 목표를 지정합니다.

```bash
ros2 launch final_project navigation.launch.py
```

Behavior Tree 시연은 custom_world에서 수정한 BT(nav_to.xml)로 실행합니다. RViz의 2D Pose Estimate로 Initial Pose를 일부러 틀리게 준 뒤 목표를 지정합니다.

```bash
ros2 launch final_project navigation.launch.py world:=custom_world map:=custom_map bt:=nav_to
```

### 1.3 실제 로봇
펌웨어는 수업의 idfsh로 ROS 환경과 분리된 셸에서 빌드하고 플래시합니다.

```bash
~/robot_navigation/scripts/idfsh "cd ~/robot_navigation/firmware/esp32 && idf.py build && idf.py -p /dev/ttyUSB0 flash"
```

펌웨어의 ROS_DOMAIN_ID는 8로 고정되어 있으므로 PC 터미널도 같은 값을 씁니다. ESP32와 PC는 USB 시리얼(460800bps)로 연결하며, full_navigation.launch.py가 micro-ROS Agent까지 함께 실행합니다. slam:=True를 주면 SLAM Toolbox로 지도를 그리면서 RViz의 Nav2 Goal로 자율주행합니다.

```bash
export ROS_DOMAIN_ID=8
ros2 launch final_project full_navigation.launch.py slam:=True
```

그린 지도는 다음 명령으로 저장합니다.

```bash
ros2 run nav2_map_server map_saver_cli -f ~/robot_navigation/colcon_ws/map/final_map
```

저장한 final_map으로 자율주행할 때는 AMCL과 수정한 BT(nav_to.xml)를 씁니다. RViz의 2D Pose Estimate로 초기 위치를 준 뒤 목표를 지정합니다.

```bash
ros2 launch final_project full_navigation.launch.py
```

주행 중 USB가 빠졌다가 다시 꽂히면 Agent가 끊긴 포트를 계속 붙잡고 있어 다시 연결되지 않습니다. 이때는 Agent를 런치에서 빼고 agent-watch로 따로 실행합니다.

```bash
~/robot_navigation/scripts/agent-watch /dev/ttyUSB0
```

```bash
ros2 launch final_project full_navigation.launch.py slam:=True agent:=false
```

실습 노트북에서는 scripts/field.sh로 위 단계를 명령 하나씩으로 실행합니다(sync, flash, map, savemap, nav, calib).

## 2. 필수 의존성
- Ubuntu 24.04, ROS2 Jazzy (ros-jazzy-desktop)
- Gazebo Harmonic, ros_gz_bridge, turtlebot3 관련 패키지 (시뮬레이션)
- Nav2 (ros-jazzy-navigation2, ros-jazzy-nav2-bringup), MPPI Controller 포함
- SLAM Toolbox (ros-jazzy-slam-toolbox)
- tf_transformations (갇힘 탈출 FSM 노드의 쿼터니언 변환)
- rmw_cyclonedds_cpp
- micro-ROS Agent: 수업가이드대로 작업 공간에 빌드한 micro_ros_agent 패키지
- ESP-IDF v5.5.5, micro_ros_espidf_component (firmware/esp32/main/idf_component.yml)
- Groot2 v1.10.0 (/opt/groot2), Arduino IDE (/opt/arduino-ide)

## 3. 이론적 배경

### 3.1 FSM과 Behavior Tree
FSM은 현재 상태와 상태 사이의 전이 조건만으로 행동을 정하는 방식입니다. 상태가 적으면 그림 하나로 전체 동작을 설명할 수 있지만, 상태가 늘어날수록 모든 상태 쌍의 전이 조건을 새로 정해야 해서 확장하기 어렵습니다.

Behavior Tree는 매 tick마다 루트부터 노드를 실행하고, 각 노드는 SUCCESS, FAILURE, RUNNING 중 하나를 반환합니다. Nav2에서는 bt_navigator가 BT XML을 읽어 planner, controller, behavior 서버를 지휘합니다. 이번 프로젝트의 BT는 제어 노드로 구성했습니다.
- Sequence: 자식을 왼쪽부터 실행하고, 하나라도 실패하면 실패합니다.
- Fallback: 자식을 왼쪽부터 시도하고, 하나라도 성공하면 성공합니다.
- PipelineSequence: 앞 단계를 계속 다시 실행하면서 뒤 단계를 진행합니다. 경로를 갱신하면서 주행할 때 씁니다.
- RecoveryNode: 왼쪽 행동이 실패하면 오른쪽 복구 행동을 실행하고 왼쪽을 다시 시도하며, 정해진 횟수를 넘기면 실패합니다.
- RoundRobin: 호출될 때마다 다음 자식에게 차례를 넘깁니다.

### 3.2 SLAM과 위치 추정
SLAM Toolbox는 새 스캔을 앞선 스캔과 맞춰 로봇 위치를 보정하면서 점유 격자 지도를 그리고, 지나온 곳에 다시 오면 루프 클로저로 누적 오차를 보정합니다. 스캔 매칭의 초기값은 오도메트리이므로, 오도메트리의 회전각이 틀리면 스캔이 다른 자리에 겹쳐 지도가 어긋납니다.

AMCL은 지도 위에 입자를 뿌리고, 각 입자 위치에서 예상되는 스캔과 실제 스캔이 얼마나 일치하는지로 가중치를 주어 위치를 추정합니다. 입자가 틀린 위치로 수렴하면 resampling을 거듭해도 그 가설만 남기 때문에, 입자를 지도 전체에 다시 뿌리는 전역 재측위가 필요합니다.

### 3.3 TF와 Odometry
Nav2에는 map → odom → base_footprint → base_link → base_scan으로 이어지는 TF가 필요합니다.
- map → odom: AMCL 또는 SLAM Toolbox가 발행하며, 오도메트리의 누적 오차를 보정하는 변환입니다.
- odom → base_footprint: 바퀴 엔코더로 적분한 로봇 위치입니다.
- base_footprint → base_link → base_scan: 차체와 LiDAR의 장착 위치로, URDF의 고정 관절로 정해집니다.

차동 구동 로봇의 오도메트리는 좌우 바퀴 이동 거리의 평균을 전진 거리로, 두 거리의 차이를 바퀴 간격으로 나눈 값을 회전각으로 계산합니다.

```cpp
float distance = 0.5f * (left_distance + right_distance);
float dtheta = (right_distance - left_distance) / (track_width * yaw_scale);
```

### 3.4 Costmap
Costmap은 지도를 격자로 나누고, 칸마다 로봇 중심이 그 칸에 올 때의 위험도를 비용으로 기록합니다. static layer는 지도 파일의 벽을, obstacle layer와 voxel layer는 LiDAR로 본 장애물을, inflation layer는 장애물 주변으로 퍼뜨린 비용을 담습니다. 장애물에서 로봇 반지름 안쪽의 칸은 충돌 칸으로 표시되어 로봇 중심이 들어갈 수 없습니다. global costmap은 planner가 경로를 계산할 때, local costmap은 controller가 속도를 계산할 때 씁니다.

### 3.5 MPPI Controller
MPPI는 매 제어 주기마다 앞으로의 속도 궤적을 무작위로 여러 개 샘플링합니다. 각 궤적에 critic들이 비용을 매기고, 비용이 낮은 궤적일수록 큰 가중치를 주어 평균한 값을 다음 속도 명령으로 정합니다. 그래서 critic 가중치는 장애물과의 거리, 경로 추종, 목표 도달 중 무엇을 더 중요하게 볼지를 정하는 값이 됩니다.

### 3.6 RTOS와 micro-ROS
FreeRTOS는 우선순위가 높은 task가 먼저 실행되는 선점형 스케줄러입니다. task 사이의 공유 데이터는 mutex로, ISR과 공유하는 데이터는 critical section으로 보호합니다. vTaskDelayUntil은 깨어나는 시각을 고정해 제어 주기를 일정하게 유지합니다.

micro-ROS는 MCU에서 ROS2 노드를 실행하고, PC의 micro-ROS Agent가 MCU의 메시지를 ROS2 DDS 네트워크로 중계합니다. 전송 방식은 시리얼(USB)과 UDP(Wi-Fi) 중 하나를 펌웨어를 빌드할 때 고릅니다.

## 4. 프로젝트 #1 저수준 장애물 회피

<p align="center"><img src="docs/images/p1_obstacle_avoidance_fsm.jpg" width="80%"></p>

ESP32가 LiDAR 거리만으로 판단해 모터를 직접 제어하는 3상태 FSM입니다.
- FORWARD: 직진합니다. 전방 통로 거리가 정지 거리보다 가까워지면 좌우를 확인해 TURN 또는 BACKUP으로 넘어갑니다.
- TURN: 넓은 쪽으로 제자리 회전합니다. 전방이 재출발 거리보다 트이면 FORWARD로, 회전 시간이 초과되면 BACKUP으로 넘어갑니다.
- BACKUP: 짧게 후진한 뒤 TURN으로 넘어가며, 후진 중 뒤가 막히면 바로 TURN으로 넘어갑니다.

회전 방향은 TURN에 들어갈 때 좌우 평균 거리가 먼 쪽으로 한 번만 정해, 회전 중 좌우로 떠는 현상을 막았습니다. 재출발 거리는 정지 거리보다 넓게 두어 경계 근처에서 직진과 회전이 반복되지 않게 했습니다.

```cpp
case FORWARD:
    if (front < STOP_DIST) {
        if (left < STOP_DIST && right < STOP_DIST) {
            changeState(BACKUP);
        } else {
            turnDir = chooseTurnDir(left, right);
            changeState(TURN);
        }
    }
    break;
case TURN:
    if (front > CLEAR_DIST) {
        changeState(FORWARD);
    } else if (elapsed > TURN_TIMEOUT_MS) {
        changeState(BACKUP);
    }
    break;
```

정지 거리 계산, 전방 통로 거리, 안전 정지 같은 세부 내용은 Project01 README에 정리했습니다.

<p align="center">
<a href="docs/videos/p1_obstacle_avoidance.mp4"><img src="docs/images/poster_p1_obstacle_avoidance.jpg" width="45%"></a>
<a href="docs/videos/p1_corner_escape.mp4"><img src="docs/images/poster_p1_corner_escape.jpg" width="45%"></a>
</p>

- 왼쪽: 의자 사이 장애물 회피 주행 (docs/videos/p1_obstacle_avoidance.mp4)
- 오른쪽: 모서리 탈출 (docs/videos/p1_corner_escape.mp4)

## 5. 프로젝트 #2 Behavior Tree

### 5.1 실패 재현: 기본 BT의 한계

<p align="center"><img src="docs/images/p4_default_bt_failure.jpg" width="80%"></p>

로봇은 원점에 있는데 RViz에서 Initial Pose를 다른 위치로 지정해 위치 추정 실패를 재현했습니다. 로봇이 자기 위치를 잘못 알면 LiDAR로 본 실제 벽이 global costmap의 엉뚱한 곳에 찍히고, 경로 계획이 경로 없음(오류 코드 208)으로 실패합니다.

Nav2 기본 BT의 복구는 costmap 비우기, 회전, 대기, 후진을 차례로 반복할 뿐 위치를 다시 추정하는 단계가 없습니다. 그래서 로봇은 위치가 틀린 채로 같은 복구를 6번 반복한 뒤 주행을 포기했습니다. 복구 중 global costmap을 비우면 위치가 틀렸다는 유일한 증거인 가짜 장애물까지 사라지기 때문에, 틀린 좌표로 경로가 생겨 엉뚱한 곳에서 도착을 보고하는 경우도 있었습니다.

### 5.2 수정한 BT (nav_to.xml)

<p align="center"><img src="docs/images/p4-bt-nav-to-main-tree.png" width="90%"></p>

주행 부분(1초마다 경로 재계획, 경로 추종)은 원본과 같게 두고, 실패를 판단하고 복구하는 부분을 다시 설계했습니다. BT가 받을 수 있는 정보는 planner와 controller가 반환하는 오류 코드뿐이므로, 어느 서버가 실패했는지로 원인을 구분했습니다.

- 경로 계획 실패(203 시작점이 지도 밖, 205 시작점이 장애물 안, 208 경로 없음): 돌아갈 길이 있으면 planner가 1초마다 새 경로를 찾기 때문에, 계획이 실패하면 위치 오류로 보고 바로 전역 재측위를 합니다. 원본은 203과 205를 복구해도 소용없는 오류로 보고 바로 주행을 포기하므로, 이 코드들을 복구 대상에 넣었습니다.
- 경로 추종 실패(105 진행 없음, 106 유효한 제어 없음): 원인이 위치 오류인지 장애물인지 오류 코드로는 알 수 없으므로 재측위 → 후진 → 대기 순서로 RoundRobin을 실행합니다. 추종 실패를 그 자리에서 다시 달리게 하면 위치가 틀린 채 재측위하기 좋은 출발점을 떠나 엉뚱한 곳으로 달려가기 때문에, 105는 바로 복구로 넘겼습니다.
- 103(유효하지 않은 경로)도 복구 대상에 넣어, 위치를 되찾은 뒤 이 오류 하나로 포기하지 않게 했습니다.
- 원본의 재측위 없는 회전과 global costmap 비우기는 뺐고, global costmap은 재측위가 끝난 뒤에만 비웁니다.
- 전체 재시도 횟수는 원본과 같은 6번입니다.

```xml
<Fallback name="ChooseRecovery">
  <Sequence name="PlanningFailed">
    <AreErrorCodesPresent name="IsLocalizationSuspect" error_code="{compute_path_error_code}" error_codes_to_check="203;205;208"/>
    <SubTree ID="GlobalRelocalize" name="GlobalRelocalize-OnPlanFail" _autoremap="true"/>
  </Sequence>
  <RoundRobin name="ControlFailedLadder">
    <SubTree ID="GlobalRelocalize" name="Level1-GlobalRelocalize" _autoremap="true"/>
    <Sequence name="Level2-BackOff">
      <ClearEntireCostmap name="ClearLocalCostmap-L2" service_name="local_costmap/clear_entirely_local_costmap"/>
      <BackUp backup_dist="0.30" backup_speed="0.15" error_code_id="{backup_code_id}"/>
    </Sequence>
    <Sequence name="Level3-WaitForPath">
      <Wait wait_duration="5.0"/>
      <ClearEntireCostmap name="ClearLocalCostmap-L3" service_name="local_costmap/clear_entirely_local_costmap"/>
    </Sequence>
  </RoundRobin>
</Fallback>
```

### 5.3 GlobalRelocalize 하위 트리

<p align="center"><img src="docs/images/p4-bt-nav-to-global-relocalize.png" width="70%"></p>

1. CheckCanRotate: 먼저 90도 회전을 시도합니다. 장애물에 붙어 돌 수 없으면 입자를 뿌리기 전에 실패하고 후진 단계로 넘어갑니다. 입자를 뿌린 뒤에 돌지 못하면 멀쩡하던 위치 추정까지 잃기 때문입니다.
2. ReinitializeGlobalLocalization: AMCL의 reinitialize_global_localization 서비스로 입자를 지도의 빈 칸 전체에 다시 뿌립니다.
3. Spin 두 바퀴: AMCL은 로봇이 일정 각도 이상 돌아야 갱신하므로, 제자리에서 돌며 스캔을 여러 번 넣어 지도와 맞는 곳으로 입자를 모읍니다.
4. costmap 모두 비우기: 틀린 위치에서 찍힌 가짜 장애물을 지워, 위치를 찾은 뒤에도 경로가 막혀 보이지 않게 합니다.

같은 하위 트리를 계획 실패 분기와 추종 실패 사다리의 1단계에서 함께 쓰므로 SubTree로 분리했습니다.

```xml
<BehaviorTree ID="GlobalRelocalize">
  <Sequence name="GlobalRelocalize">
    <Spin name="CheckCanRotate" spin_dist="1.57" error_code_id="{spin_error_code}"/>
    <ReinitializeGlobalLocalization service_name="reinitialize_global_localization"/>
    <Spin name="SpinToConverge1" spin_dist="6.28" error_code_id="{spin_error_code}"/>
    <Spin name="SpinToConverge2" spin_dist="6.28" error_code_id="{spin_error_code}"/>
    <ClearEntireCostmap name="ClearLocalCostmap-Reloc" service_name="local_costmap/clear_entirely_local_costmap"/>
    <ClearEntireCostmap name="ClearGlobalCostmap-Reloc" service_name="global_costmap/clear_entirely_global_costmap"/>
  </Sequence>
</BehaviorTree>
```

### 5.4 시연 영상

<p align="center"><a href="docs/videos/p4_bt_recovery_x2.mp4"><img src="docs/images/poster_p4_bt_recovery.jpg" width="80%"></a></p>

docs/videos/p4_bt_recovery_x2.mp4 (2배속)
- 기본 BT: 틀린 Initial Pose에서 같은 복구를 반복하다 주행을 포기합니다.
- 수정한 BT, 같은 조건: 경로 계획이 실패한 직후 전역 재측위를 하고, 입자가 한 곳으로 모인 뒤 경로를 다시 계획해 목표에 도착합니다.
- 수정한 BT, 통로 차단: 유일한 통로를 상자로 막았다가 치웠습니다. 재측위 뒤 같은 위치로 다시 수렴했고, 통로가 열린 뒤 목표에 도착합니다.

## 6. 최종 프로젝트 개요
하나의 ROS2 패키지(final_project)에 시뮬레이션과 실제 로봇 실행을 함께 담았습니다. 시뮬레이션에서는 3_lidar의 갇힘 탈출 FSM으로 custom_world를 맵핑하고, narrow_world의 네 방을 자율주행하고, Behavior Tree로 실패에서 복구했습니다. 실제 로봇에서는 Gazebo가 만들던 데이터를 ESP32와 PC 노드가 대신 만들도록 ROS2-MCU 파이프라인을 설계하고, 같은 Nav2를 실제 스캔과 오도메트리로 실행했습니다. full_navigation.launch.py 한 번으로 micro-ROS Agent, robot_state_publisher, odom_dynamic_tf, Nav2, RViz를 모두 실행합니다.

<p align="center"><img src="docs/images/p5_ros2_mcu_pipeline.jpg" width="85%"></p>

- /scan: Gazebo에서는 LiDAR 플러그인이 만들었고, 실제 로봇에서는 ESP32가 LiDAR UART 패킷을 한 바퀴씩 모아 LaserScan으로 발행합니다.
- /odom: Gazebo에서는 DiffDrive 플러그인이 만들었고, 실제 로봇에서는 ESP32가 엔코더 회전량을 적분해 Odometry로 발행합니다.
- odom → base_footprint TF: Gazebo에서는 DiffDrive 플러그인이 발행했고, 실제 로봇에서는 PC의 odom_dynamic_tf 노드가 /odom을 TF로 바꿔 발행합니다.
- base_footprint → base_scan TF: robot_state_publisher가 PCB 로봇 URDF의 고정 TF를 발행합니다.
- map → odom TF: 시뮬레이션과 같은 AMCL 또는 SLAM Toolbox가 발행합니다.
- /cmd_vel: Gazebo에서는 DiffDrive 플러그인이 바퀴를 구동했고, 실제 로봇에서는 ESP32가 구독해 좌우 바퀴의 목표 속도로 바꾸고 PI 제어로 PWM을 출력합니다.
- 연결: ESP32(FreeRTOS)와 PC의 micro-ROS Agent를 USB 시리얼로 잇고, Agent가 Nav2, SLAM Toolbox, AMCL이 있는 ROS2 네트워크로 메시지를 중계합니다.

## 7. 소스 코드 및 기타 파일 세부 설명

### 7.1 폴더 구조

```text
Project03/
├── docs/
│   ├── images/                 README 그림, 영상 썸네일
│   ├── videos/                 시연 영상
│   ├── presentation/           발표 자료 HTML 원본
│   └── final_project.pdf       발표 자료
├── robot_navigation/
│   ├── colcon_ws/
│   │   ├── behavior_trees/     nav_to.xml, Nav2 원본 BT
│   │   ├── map/                custom_map, narrow_map, final_map
│   │   ├── rviz/               final_config.rviz, mapping.rviz, navigation.rviz
│   │   └── src/final_project/  ROS2 패키지
│   ├── firmware/esp32/         ESP-IDF 펌웨어
│   └── scripts/                arduino-ide, groot2, idfsh, agent-watch, field.sh
└── README.md
```

```text
src/final_project/
├── config/
│   ├── nav2_params.yaml                  Nav2 전체 설정 (costmap, MPPI, AMCL, BT)
│   ├── mapper_params_online_async.yaml   시뮬레이션 맵핑용 SLAM Toolbox 설정
│   ├── bridge_twist.yaml                 Nav2용 Gazebo 브리지 (cmd_vel = Twist)
│   ├── bridge_stamped.yaml               갇힘 탈출 FSM용 브리지 (cmd_vel = TwistStamped)
│   └── gz_gui_*.config                   시연 화면의 Gazebo 카메라 설정
├── final_project/
│   ├── odom_dynamic_tf.py                /odom → odom→base_footprint TF
│   ├── simple_yaw_oa_recovery.py         갇힘 탈출 FSM 노드
│   └── phone_bridge.py                   스마트폰 앱 연결 노드 (선택 실행)
├── launch/
│   ├── full_navigation.launch.py         실제 로봇 전체 실행
│   ├── nav_bringup_final.launch.py       실제 로봇용 Nav2 bringup
│   ├── pcb_robot_state_publisher.launch.py  PCB 로봇 URDF 고정 TF
│   ├── world.launch.py                   Gazebo, 로봇, 브리지
│   ├── mapping.launch.py                 시뮬레이션 맵핑
│   └── navigation.launch.py              시뮬레이션 자율주행
├── models/turtlebot3_burger/             시뮬레이션 로봇 모델
├── urdf/pcb_robot.urdf
├── worlds/                               custom_world.world, narrow_world.world (setup.py 미포함)
├── package.xml, setup.cfg, setup.py
└── test/
```

### 7.2 갇힘 탈출 FSM (simple_yaw_oa_recovery.py)

<p align="center"><img src="docs/images/p2_stuck_escape_fsm.jpg" width="80%"></p>

3_lidar 수업 코드의 MOVE, TURN 상태에 STUCK 상태를 추가했습니다.
- MOVE: 직진합니다. 정면 60도의 최소 거리가 정지 거리 이하가 되면, 좌우 평균 거리가 큰 쪽으로 작게 회전할 목표 방향을 정하고 TURN으로 넘어갑니다.
- TURN: 제자리 회전하고, 목표 방향에 도달하면 MOVE로 넘어갑니다.
- STUCK: 모서리에서는 조금 돌아도 앞이 막혀 MOVE와 TURN만 반복합니다. 그래서 일정 시간 위치 변화가 없으면 갇힌 것으로 판단해 후진한 뒤 넓은 쪽으로 크게 회전합니다.

상태 전이는 두 콜백에 나뉘어 있습니다. scan 콜백은 주변 거리로 정하는 전이(MOVE → TURN, TURN → MOVE, STUCK → TURN)를 맡습니다. 시간이 지나도 위치가 변하지 않는다는 사실은 위치와 시각으로만 알 수 있으므로, 정체 판단(MOVE·TURN → STUCK)은 odom 콜백에서 합니다.

```python
if self.progress_time is None or dx * dx + dy * dy >= 0.05 ** 2:
    self.progress_position = (position.x, position.y)
    self.progress_time = self.current_time
elif self.current_time - self.progress_time >= 5.0:
    self.state = "STUCK"
    self.recovery_start = self.current_time
```

기준 위치에서 일정 거리 이상 벗어날 때마다 기준 위치와 시각을 새로 잡고, 기준이 오래 갱신되지 않으면 STUCK으로 넘어갑니다. 시각은 메시지에 찍힌 시뮬레이션 시간을 써서, 시뮬레이션이 느려져도 판단 기준이 유지됩니다.

```python
if self.state == "STUCK":
    rear_vals = [distance for distance in scan.ranges[150:211] if math.isfinite(distance)]
    rear_min = min(rear_vals) if rear_vals else 0.0

    if self.current_time - self.recovery_start < 1.0 and rear_min > self.front_threshold:
        ts.twist.linear.x = -self.linear_speed / 2
    else:
        turn_dir = 1 if left_avg > right_avg else -1
        self.target_yaw = self.normalize_angle(self.current_yaw + turn_dir * math.pi / 2)
        self.state = "TURN"
        self.progress_time = None
```

뒤쪽에 유효한 거리값이 없으면 막힌 것으로 보고 후진하지 않습니다. 탈출 회전은 기존 TURN 상태를 그대로 쓰고 목표 각도만 크게 잡습니다. TURN으로 넘길 때 정체 기준을 비우는데, 비우지 않으면 후진하지 못한 경우 다음 odom 콜백에서 바로 다시 STUCK으로 판정되어 탈출 회전을 끝내지 못합니다.

### 7.3 Nav2 설정 (nav2_params.yaml)
12-06 실습의 10_costmap 설정에서 출발해, 실험으로 효과를 확인한 값만 바꿨습니다.

#### Global Costmap과 Local Costmap

<p align="center"><img src="docs/images/p3_costmap_global_local.jpg" width="85%"></p>

global costmap은 저장한 지도 전체에 static, obstacle, inflation 층을 겹쳐 그리고, planner(NavFn)가 경로를 계산할 때 씁니다. local costmap은 로봇 주변 일정 범위만 voxel, inflation 층으로 실시간 스캔을 그리고, controller(MPPI)가 속도를 계산할 때 씁니다. 좌표계와 갱신 주기도 다르게 두었습니다. 경로는 지도 기준으로 가끔 갱신하면 되지만, 제어는 바퀴 기준(odom)으로 빠르게 변하는 주변을 따라가야 하기 때문입니다.

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      global_frame: odom
      rolling_window: true
      resolution: 0.025
      plugins: ["voxel_layer", "inflation_layer"]
global_costmap:
  global_costmap:
    ros__parameters:
      global_frame: map
      resolution: 0.05
      plugins: ["static_layer", "obstacle_layer", "inflation_layer"]
```

#### Local Costmap 해상도

<p align="center"><img src="docs/images/p3_costmap_resolution.jpg" width="85%"></p>

narrow_world 북쪽 복도의 두 상자 사이 틈은 로봇 지름보다 조금 넓은 정도입니다. 격자가 크면 상자 면이 칸 단위로 안쪽으로 당겨져 그려져, 로봇 중심이 지날 수 있는 칸이 거의 남지 않습니다. local costmap에서 그 칸이 닫히면 MPPI 궤적 대부분이 높은 비용을 받아, 틈 앞에서 제자리에 머무는 궤적이 선택됩니다.

local costmap 해상도만 0.05m에서 0.025m로 줄여 틈 안에 열린 칸을 여러 개 확보했습니다. 틈 한가운데 칸이 가장 싸서 MPPI 궤적이 틈 중앙으로 모입니다. global costmap은 해상도가 지도 파일에 묶여 있어 파라미터만 바꿔서는 적용되지 않았고, 더 잘게 만든 지도로 시험해도 순회 시간에 차이가 없어 0.05m를 유지했습니다.

global costmap에서 장애물 층을 빼는 방법도 시험했습니다. 경로가 장애물을 모르게 되어 서쪽 원기둥 앞에서 오래 머물고 동쪽 원기둥에 더 가깝게 붙어서 쓰지 않았습니다. inflation 값은 로봇 반지름 바깥의 비용만 바꾸므로 틈이 열리는지에는 영향을 주지 않습니다.

#### MPPI critic 조합
critic 하나의 가중치만 바꾼 설정들을 북쪽 틈과 동쪽 원기둥 지그재그 구간에서 반복 주행해 비교했습니다.
- CostCritic을 올리면 장애물에서 멀어지는 쪽으로 끌려갑니다. 틈 한가운데의 inflation 비용까지 크게 보게 되어 북쪽 틈 앞에서 멈췄고, 동쪽에서는 원기둥과 가장 멀리 돌았지만 느려졌습니다.
- CostCritic을 내리면 원기둥에 조금 더 붙었고, 북쪽 틈에서 복구 동작이 늘었습니다.
- PathAlignCritic을 끄면 planner 경로에 겹쳐 달리라는 제약이 사라져 지그재그를 곧게 질러갔습니다. 가장 빨랐지만 원기둥에 가장 가깝게 붙었습니다.
- PathFollowCritic을 올리면 경로 앞쪽으로 서두르며 빨라졌지만, 원기둥에 가까워지고 복구 동작이 생겼습니다.

세 critic은 모두 장애물과의 거리와 빠른 통과 사이의 균형을 정합니다. planner 경로는 global costmap의 inflation 덕분에 장애물에서 떨어져 있으므로, 경로를 따르게 하는 critic이 약해지면 MPPI가 장애물 가장자리로 지름길을 탑니다. 기준 가중치가 북쪽 틈을 모두 통과하면서 원기둥과의 거리를 가장 넓게 유지해 그대로 썼습니다.

```yaml
critics: [
  "ConstraintCritic", "CostCritic", "GoalCritic",
  "GoalAngleCritic", "PathAlignCritic", "PathFollowCritic",
  "PathAngleCritic", "PreferForwardCritic"]
CostCritic:
  enabled: true
  cost_power: 1
  cost_weight: 3.81
PathAlignCritic:
  enabled: true
  cost_power: 1
  cost_weight: 14.0
  max_path_occupancy_ratio: 0.05
PathFollowCritic:
  enabled: true
  cost_power: 1
  cost_weight: 5.0
```

### 7.4 실제 로봇 런치
full_navigation.launch.py는 micro-ROS Agent, robot_state_publisher, odom_dynamic_tf, Nav2, RViz를 한 번에 실행합니다. 파일 경로는 get_package_share_directory와 작업 공간 기준 경로로 구성했습니다. 인자로는 slam(맵핑 여부), map(지도 이름), bt(BT 이름), agent(Agent 실행 여부), transport(serial 또는 udp), device(시리얼 포트), rviz를 받습니다.

nav_bringup_final.launch.py는 시뮬레이션과 같은 nav2_params.yaml을 쓰고, RewrittenYaml로 실제 로봇에 맞는 값만 덮어씁니다.
- robot_radius와 inflation_radius를 PCB 로봇 크기에 맞췄습니다.
- MPPI 속도 한계를 펌웨어의 바퀴 속도 한계 안으로 낮췄습니다.
- 실제 로봇은 회전이 느려 기본 진행 기준(10초에 0.5m)을 채우지 못하고 진행 실패가 반복되어, 진행 기준을 완화했습니다.
- 지도 주행은 nav_to.xml을 씁니다. 맵핑할 때는 AMCL이 없어 재측위 복구를 쓸 수 없으므로 Nav2 원본 BT를 씁니다.

nav2_params.yaml에는 실제 로봇 맵핑용으로 slam_toolbox의 transform_timeout을 추가했습니다. 실제 스캔은 발행 시각이 측정 시각보다 늦게 찍히므로, map → odom TF를 더 앞당겨 발행해야 controller가 TF를 조회할 수 있습니다.

```python
params_file = RewrittenYaml(
    source_file=os.path.join(pkg_dir, 'config', 'nav2_params.yaml'),
    param_rewrites={
        'robot_radius': '0.13',
        'inflation_radius': '0.40',
        'vx_max': '0.22',
        'vx_min': '-0.12',
        'wz_max': '1.0',
        'laser_max_range': '12.0',
        'required_movement_radius': '0.15',
        'movement_time_allowance': '15.0',
        'bt_navigator.ros__parameters.default_nav_to_pose_bt_xml':
            PathJoinSubstitution([WS_DIR, 'behavior_trees', [bt_name, '.xml']]),
    },
    convert_types=True,
)
```

### 7.5 odom_dynamic_tf.py
ESP32는 /odom만 발행하고 TF는 직접 방송하지 않습니다. Odometry 메시지에 부모 프레임(odom), 자식 프레임(base_footprint), 위치와 자세가 모두 들어 있으므로, 이 노드가 그 값을 TransformStamped로 옮겨 방송합니다. ESP32의 발행 설정과 QoS를 맞추려고 sensor_data(best effort)로 구독합니다.

```python
transform.header.stamp = msg.header.stamp
transform.header.frame_id = msg.header.frame_id
transform.child_frame_id = msg.child_frame_id
transform.transform.translation.x = msg.pose.pose.position.x
transform.transform.translation.y = msg.pose.pose.position.y
transform.transform.rotation = msg.pose.pose.orientation
self.broadcaster.sendTransform(transform)
```

### 7.6 ESP32 펌웨어 (main.cpp)

<p align="center"><img src="docs/images/p5_rtos_tasks.jpg" width="85%"></p>

- encoder ISR: 네 바퀴 엔코더 A, B 핀의 상승·하강 edge마다 쿼드러처 표로 count를 증감합니다.
- control_task (우선순위 가장 높음, core 1 고정): vTaskDelayUntil로 일정한 주기에 실행됩니다. 엔코더 count로 오도메트리를 적분하고, 최신 cmd_vel로 좌우 바퀴 목표 속도를 정해 PI 제어로 PWM을 출력합니다.
- lidar_task (우선순위 중간, core 1 고정): LiDAR UART 패킷을 들어오는 대로 읽어 한 바퀴 거리 배열을 채우고, 패킷이 없으면 UART 대기로 쉽니다.
- micro_ros_task (우선순위 낮음): 노드, publisher, subscriber, timer를 만들고 executor를 돌리며 /scan, /odom 발행과 /cmd_vel 구독을 처리합니다. rclc 호출은 이 task에서만 합니다.

control_task의 주기가 밀리면 바퀴 속도와 오도메트리가 함께 틀어지므로 가장 높은 우선순위를 주었습니다. 통신은 조금 늦어도 제어에 영향이 없어 가장 낮게 두었습니다. task 사이의 공유 값(odom, cmd_vel, scan)은 mutex로, ISR과 공유하는 엔코더 count는 spinlock critical section으로 보호합니다.

```cpp
while (true) {
    vTaskDelayUntil(&last_wake, period);

    // 1) encoder -> 바퀴별 이동 거리
    read_encoder_counts(counts);
    // ...
    // 같은 쪽 앞·뒤 바퀴 평균을 그쪽 바퀴 이동 거리로 사용
    float left_distance = 0.5f * (distance[FL] + distance[RL]);
    float right_distance = 0.5f * (distance[FR] + distance[RR]);
    // 2) odometry 적분
    integrate_odometry(pose, left_distance, right_distance,
                       TRACK_WIDTH, cal.yaw_scale, step_distance, step_dtheta);

    if (xSemaphoreTake(odom_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
        odom_state.pose = pose;
        // ...
        xSemaphoreGive(odom_mutex);
    }

    // 3) 최신 cmd_vel 읽기 (끊겼으면 정지)
    // ...

    // 4) 목표 바퀴 속도 -> PWM
    twist_to_wheel_speeds(command_linear, command_angular,
                          TRACK_WIDTH * cal.yaw_scale, MAX_WHEEL_SPEED,
                          target_left, target_right);
    int left_pwm = wheel_pwm(target_left, measured_left, left_integral, cal);
    int right_pwm = wheel_pwm(target_right, measured_right, right_integral, cal);
    drive(cal.motor_sign[0] * left_pwm, cal.motor_sign[1] * right_pwm);
}
```

- wheel_pwm은 목표 속도에 비례한 피드포워드, 바닥 마찰을 이기는 최소 출력(deadband), 속도 오차의 PI 보정을 더해 PWM을 정합니다.
- 목표 바퀴 속도가 한계를 넘으면 좌우 비율을 유지한 채 함께 줄여 회전 반경을 유지합니다.
- /scan은 한 바퀴가 끝난 시점에 발행하므로 stamp를 한 바퀴 시간만큼 앞당겨 첫 측정점 시각에 맞춥니다. LiDAR 원시 각도는 ROS 기준(정면 0도, 반시계 방향 증가)으로 바꿔 담습니다.
- /odom은 timer 콜백에서 일정한 주기로 발행하고, 자세는 yaw만 있는 쿼터니언으로 표현합니다.
- micro-ROS Agent와 주기적으로 시각을 동기화해 메시지 stamp를 PC 시각에 맞춥니다.
- 보정값(바퀴·모터 방향, LiDAR 정면 각도, 회전 보정 계수, deadband, PI 이득)은 calib.h에 모아 NVS에 저장하고, /calib 토픽으로 실행 중에 바꿀 수 있습니다.

### 7.7 스크립트
- arduino-ide, groot2: /opt에 설치한 AppImage를 실행합니다.
- idfsh: ROS 환경 변수가 섞이지 않은 셸에서 ESP-IDF를 활성화하고 명령을 실행합니다.
- agent-watch: 시리얼 포트를 감시하다가 포트가 생기면 보드를 리셋하고 micro-ROS Agent를 실행하며, 포트가 사라지면 Agent를 종료합니다.
- field.sh: 실습 노트북에서 저장소 받기와 빌드(sync), 펌웨어 플래시(flash), 맵핑(map), 지도 저장(savemap), 자율주행(nav), 보정 명령(calib)을 실행합니다.

## 8. 최종 프로젝트 결과

### 8.1 custom_world 맵핑

<p align="center"><a href="docs/videos/p2_mapping_custom_world_x4.mp4"><img src="docs/images/poster_p2_mapping.jpg" width="80%"></a></p>

사람이 조작하지 않아도 갇힘 탈출 FSM만으로 로봇이 돌아다니며 지도를 채웠습니다. 완성된 지도의 벽, 원기둥, 상자 위치는 수업의 custom_map과 일치했습니다. FSM에는 목적지가 없어 빈 곳을 찾아가지 않으므로 벽 뒤 일부는 탐색하지 못한 채 남았습니다.

### 8.2 narrow_world 자율주행

<p align="center"><a href="docs/videos/p3_narrow_tour_x4.mp4"><img src="docs/images/poster_p3_narrow_tour.jpg" width="80%"></a></p>

가운데 방에서 출발해 북 → 서 → 남 → 동 → 가운데 순서로 이어 달려 모든 구간에 도착했습니다.
- 북쪽: 두 상자 사이의 좁은 틈을 멈추지 않고 통과했습니다.
- 서쪽: 복도 한가운데 원기둥이 LiDAR에 잡히자 경로가 옆으로 비켜 그려졌습니다.
- 남쪽: 장애물이 없는 복도를 지났습니다.
- 동쪽: 좌우로 번갈아 놓인 원기둥 사이를 지그재그로 통과했습니다.

local costmap 해상도를 바꾸기 전에는 북쪽 틈 앞에서 MPPI가 궤적을 찾지 못해 머뭇거리고 순회에 실패하는 경우가 있었습니다. 해상도를 바꾼 뒤에는 반복한 순회가 모두 성공했습니다.

### 8.3 Behavior Tree 실패 복구
- 틀린 Initial Pose로 경로 계획이 실패하는 경우, 기본 BT는 반복한 시행에서 한 번도 목표에 도착하지 못했고 수정한 BT는 모든 시행에서 재측위한 뒤 도착했습니다.
- 틀린 Initial Pose로 경로 추종이 먼저 실패하는 경우, 수정한 BT가 출발점에서 바로 재측위해 모든 시행에서 도착했습니다.
- 경로 위에 상자를 놓아도 돌아갈 길이 있으면 planner가 새 경로를 찾아, 두 BT 모두 복구 없이 도착했습니다.
- 통로를 막았다가 치운 경우, 재측위 뒤 같은 위치로 다시 수렴했고 통로가 열린 뒤 다시 계획해 도착했습니다.

### 8.4 실제 로봇 자율주행

<p align="center"><img src="docs/images/p5_real_robot_map_photo.jpg" width="60%"></p>

Gazebo 자리에 ESP32 로봇을 넣고, 시뮬레이션과 같은 Nav2를 실제 스캔과 오도메트리로 실행했습니다. slam:=True로 실행해 SLAM Toolbox가 지도를 그리는 동안 RViz의 Nav2 Goal로 목표를 주어 자율주행했습니다. 실제 로봇에서만 생긴 문제는 원인을 찾아 해결했습니다.

<p align="center"><img src="docs/images/p5_sim_to_real.jpg" width="85%"></p>

**목표를 주면 조금 움직이다 바로 멈춤**
- 원인: 실제 스캔은 발행 시각이 측정 시각보다 늦게 찍혀, SLAM Toolbox가 발행한 map → odom TF가 현재 시각보다 늦었습니다. controller가 현재 시각의 TF를 조회하지 못해 주행이 중단되었습니다.
- 해결: slam_toolbox의 transform_timeout을 늘려 map → odom TF를 앞당겨 발행했습니다.

**앞뒤로만 움직이다 멈춤**
- 원인: 제자리 회전이 약하고 느려 진행 기준을 채우지 못했고, 진행 실패와 복구 동작이 반복되었습니다.
- 해결: 바닥 마찰을 이기도록 모터 최소 출력(deadband)을 올리고, 실제 로봇용 진행 기준을 완화했습니다.

**SLAM 지도에 같은 벽이 여러 겹으로 어긋나 그려짐**
- 원인: 4륜 로봇은 제자리 회전할 때 바퀴가 바닥에 옆으로 끌리며 미끄러지는데, 엔코더는 바퀴가 돈 양만 세므로 오도메트리가 실제보다 더 많이 돌았다고 계산했습니다. 틀린 회전각을 초기값으로 받은 스캔 매칭이 새 스캔을 다른 자리에 겹쳤습니다.
- 확인: 같은 회전에서 엔코더로 계산한 회전각과, 회전 전후 스캔을 맞춰 구한 실제 회전각을 비교했습니다.
- 해결: 오도메트리 회전각 계산에 쓰는 회전 보정 계수(yaw_scale)를 스캔으로 구한 회전각에 맞춰 조정했습니다.

**ESP32 Wi-Fi 연결**
- 실습실 Wi-Fi는 ESP32의 접속을 거부했고, 휴대폰 핫스팟은 지연과 패킷 손실이 커서 /scan, /odom이 제대로 들어오지 않았습니다.
- USB 시리얼로 연결했습니다. 921600bps에서는 통신이 깨지는 USB 포트가 있어 460800bps를 썼습니다.

## 9. 최종 프로젝트 시연 영상

<p align="center">
<a href="docs/videos/p5_real_robot_nav_x2.mp4"><img src="docs/images/poster_p5_real_robot.jpg" width="80%"></a>
</p>

- docs/videos/p5_real_robot_nav_x2.mp4: 실제 로봇 자율주행 (2배속)
- docs/videos/p5_real_robot_rviz.mp4: 실제 로봇 주행 중 RViz 화면 (SLAM 지도, 경로, MPPI 궤적)
- docs/videos/p2_mapping_custom_world_x4.mp4: custom_world 맵핑 (4배속)
- docs/videos/p3_narrow_tour_x4.mp4: narrow_world 네 방 자율주행 (4배속)
- docs/videos/p4_bt_recovery_x2.mp4: Behavior Tree 실패 복구 (2배속)
- docs/videos/p1_obstacle_avoidance.mp4, docs/videos/p1_corner_escape.mp4: 프로젝트 #1

## 10. 기타 참고 사항
- 발표 자료는 docs/final_project.pdf이고, HTML 원본은 docs/presentation/final_project.html입니다.
- 시뮬레이션 맵핑에서 갇힘 탈출 FSM 노드는 TwistStamped로, Nav2는 Twist로 cmd_vel을 보내므로 Gazebo 브리지를 bridge_stamped.yaml과 bridge_twist.yaml로 나눴습니다.
- 펌웨어를 Wi-Fi(UDP)로 쓸 때는 field.sh transport wifi와 field.sh setwifi로 sdkconfig의 전송 방식과 Wi-Fi 정보를 바꿔 다시 플래시하고, full_navigation.launch.py를 transport:=udp로 실행합니다.
- 보정값은 보드 NVS에 저장되므로 펌웨어를 다시 올려도 유지됩니다. 처음 올린 보드는 calib.h의 기본값을 씁니다.
- phone_bridge.py는 같은 네트워크의 스마트폰 앱에 지도와 위치를 보내고, 앱에서 지정한 목표를 Nav2에 넘기는 노드입니다. 시연에서는 쓰지 않아 기본값으로 꺼 두었습니다.
