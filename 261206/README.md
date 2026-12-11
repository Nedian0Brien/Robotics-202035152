# 261206 실습 기술문서
- 일시: 2026-12-06(일), 로보틱스AI 수업 8강
- 작성자: 202035152 박민재

## 1. 수행 과정
> Nav2를 실행해 /cmd_vel 메시지 타입 불일치를 찾아 고치고 2D Goal Pose로 자율주행했습니다. Global·Local Costmap을 RViz에서 확인하고 nav2_params.yaml로 로봇 반지름을 조정했으며, Dijkstra와 A* 경로 탐색 코드를 완성해 탐색 노드 수를 비교했습니다.

### 진행 내용
1. Navigation2, Nav2의 Action Server, Lifecycle Node 학습
2. Nav2 bringup 실행, 2D Pose Estimate와 2D Goal Pose로 자율주행
3. 9_navigation 패키지로 /cmd_vel 메시지 타입 불일치 해결
4. Costmap, Costmap Layer, Global Planner 학습
5. RViz에서 Global·Local Costmap 확인
6. 10_costmap 패키지로 nav2_params.yaml을 패키지 안에서 관리, robot_radius 조정
7. Dijkstra와 A* 경로 탐색 코드 작성과 비교
8. Frontier Exploration, Local Planner, Look-ahead, MPPI 학습

## 2. 이론적 배경

### 2.1 Navigation2
- 지도 위에서 장애물을 피해 목적지까지 이동하는 자율주행 소프트웨어 패키지
- Localization과 마찬가지로 지도 필요
- 실시간 Localization 필요
- 정적·동적 장애물 인식과 회피
- 서버들 간의 Action 통신과 Behavior Tree로 작동
  - Action: 오래 걸리는 과정을 지속적으로 수행하며 피드백 전달, 완료 시 성공·실패 여부 반환

### 2.2 Nav2의 Action Server
- Planner Server: 목적지까지 가는 최적의 전체 경로 계획
- Controller Server: 경로를 따라가기 위한 속도 명령 계산
- Behavior Server: 경로를 찾지 못하거나 위치 추정이 실패할 때 위기 탈출(Recovery)
- BT Navigator Server: Behavior Tree로 전체 주행 흐름 총괄
- 역할을 서버별로 나눠 서로 견제 → 경로 계획이 끝나기 전에 속도 명령이 나가지 않도록 하는 등 안전 보장

### 2.3 Lifecycle Node
- Nav2의 모든 서버를 통제하는 상태 관리 시스템
- 안전을 위해 실행 순서와 전제 조건 부여
- 4대 Lifecycle 상태
  1. Unconfigured: 노드가 막 켜져 메모리에 올라갔지만 대기하는 상태
  2. Inactive: 설정 파일을 읽어 필요한 메모리를 할당받았지만, 아직 데이터를 주고받지 않는 상태
  3. Active: 토픽을 publish·subscribe하며 내비게이션이 작동하는 상태
  4. Finalized: 종료 전에 메모리와 리소스를 반납한 상태
- 상태를 바꾸는 명령(Transition): Configure, Activate, Deactivate, Cleanup, Shutdown, Destroy

### 2.4 계획(Planning)
- Global Path: 지도를 보고 시작점부터 목표 지점까지 짠 전체 경로
- Global Planner: Global Path를 계획하는 주체
- 목표까지 도착하는 것에 더해, 벽에 붙지 않고 통로 가운데로 가는 안전한 경로 필요

### 2.5 Costmap
- 안전하게 경로를 계획할 수 있도록 주변 환경 정보를 2차원 격자 형태로 수치화한 비용 지도
- 지도는 장애물·빈 곳·모름 세 가지 값만 사용, Costmap은 칸마다 0~255의 비용 부여
- 지도는 로봇 크기를 고려하지 않으므로, Costmap에서 로봇 크기를 반영해 장애물 둘레에 안전거리 확보
- 비용 값
  - NO_INFORMATION: 모르는 지역
  - LETHAL_OBSTACLE: 장애물, 로봇 중심이 위치하면 충돌
  - INSCRIBED_INFLATED_OBSTACLE: 로봇 중심이 위치하면 반지름 때문에 몸체가 장애물에 닿는 구역
  - Inflation Area: 장애물에서 멀어질수록 비용이 낮아지는 구역
  - FREE_SPACE: 비용 없이 이동 가능한 공간
- Global Planner는 비용이 낮은 칸을 따라 경로 계획

### 2.6 Costmap Layer
- Static Layer: 지도 작성 때 확인한 고정 장애물
- Obstacle Layer / Voxel Layer: 센서로 실시간 감지한 장애물
- Inflation Layer: 장애물 둘레의 내접·팽창 구역
- Global Costmap: 지도 전체, map 좌표계 기준
- Local Costmap: 로봇을 중심으로 한 작은 사각형 구역만 로봇을 따라다니며 빠르게 갱신(rolling window)

### 2.7 Global Planner
- Dijkstra
  - 출발지부터 도착지까지 모든 격자 탐색
  - f(n) = g(n)
  - 장점: 항상 최적 경로 탐색
  - 단점: 연산량, 메모리
- A*
  - Dijkstra + 휴리스틱
  - 해당 노드까지의 비용 + 목적지까지 남은 거리, 목적지 방향 위주로 우선 탐색
  - f(n) = g(n) + h(n)
    - g(n): 시작 지점에서 현재 노드까지 실제 이동 비용
    - h(n): 현재 노드에서 목표 지점까지의 예상 비용(휴리스틱)
  - 휴리스틱으로 주로 맨해튼 거리, 유클리드 거리 사용
  - 장점: 빠른 속도, 적은 연산량과 메모리
  - 단점: 비교적 덜 최적화된 경로

### 2.8 행동(Action)
- 인지와 계획 결과에 맞춰 이동 명령 생성
- Frontier Exploration(탐험)
  - 지도에 미관측 영역이 많을 때 사용
  - 빈 공간과 미관측 영역이 맞닿은 경계(frontier)를 목표로 이동하며 지도 확장
- Local Planner(Controller)
  - Local Costmap 기반으로 실시간 장애물 회피 경로 계획
  - Global Path를 따라가되, Global Planner가 고려하지 않은 움직이는 장애물을 LiDAR로 감지해 회피
  - 실제 속도 명령은 Controller Server가 발행

### 2.9 경로 추종(Look-ahead)
- 경로는 waypoint 리스트를 이은 선분 → 점마다 멈추고 회전하지 않도록 연속 움직임으로 변환 필요
- Look-ahead: 경로상에서 일정 거리(look-ahead distance) 앞의 점을 목표로 곡률과 각속도 계산
- Single Look-ahead의 문제
  - 거리가 너무 짧으면 점마다 꺾이며 흔들림
  - 거리가 너무 길면 U자 커브에서 벽을 가로질러 가려 함
- 해결책
  - Look-ahead Distance 단축
  - Look-ahead Point 방향 검사
  - Adaptive Look-ahead: 경로 곡률이 크면 짧게, 완만하면 길게

### 2.10 Local Planner: MPPI
- Model Predictive Path Integral, ROS2 Jazzy의 기본 Local Controller
- 로봇이 물리적으로 낼 수 있는 움직임에 노이즈를 넣어 수천 개의 시나리오를 시뮬레이션
- Critic들이 시나리오마다 자기 항목을 채점하고, 합산 점수가 가장 좋은 시나리오 선택
  - Constraint: 물리적 한계를 어기는 시나리오 감점
  - Cost: Costmap 비용이 낮은 시나리오 선호
  - Goal, GoalAngle: 목적지까지의 거리, 도착 방향
  - PreferForward: 전진 선호
  - PathFollow, PathAlign, PathAngle: Global Path와의 거리, 겹침 정도, 진행 방향
- Critic 설정과 가중치는 nav2_params.yaml의 controller_server에서 관리

## 3. 실습

### 3.1 Nav2 자율주행과 /cmd_vel 타입 수정 (9_navigation)
- Gazebo World 실행 후 nav2_bringup의 bringup_launch.py에 지도와 use_sim_time:=true, autostart:=true를 넣어 실행
- ros2 lifecycle get으로 bt_navigator, planner_server, controller_server, behavior_server가 모두 active인지 확인
- RViz에서 2D Pose Estimate로 초기 위치, 2D Goal Pose로 목적지 지정

#### 결과 및 분석
- 목적지를 지정해도 로봇이 움직이지 않고, controller_server가 "Failed to make progress"로 실패
- 네 서버가 모두 active였으므로 속도 명령을 내는 controller_server 쪽을 의심해 ros2 topic info -v /cmd_vel 실행
- /cmd_vel 한 토픽에 두 메시지 타입이 섞여 있음
  - 퍼블리셔(Nav2): geometry_msgs/msg/Twist
  - 서브스크라이버(ros_gz_bridge): geometry_msgs/msg/TwistStamped
- Pub/Sub 통신은 메시지 타입이 같아야 하므로, 브리지가 Nav2의 속도 명령을 받지 못한 것이 원인

#### 코드 수정
- 9_navigation 패키지를 만들고 8_custom_config의 모델, World launch, spawn launch, 브리지 yaml 복사
- World launch 이름을 nav_world.launch.py로 바꾸고, spawn launch와 모델·브리지 경로를 9_navigation으로 변경
- 브리지 yaml의 cmd_vel 타입을 Twist로 변경

nav_world.launch.py

```python
    launch_file_dir2 = os.path.join(get_package_share_directory('9_navigation'), 'launch')
```

spawn_my_bugger.launch.py

```python
    urdf_path = os.path.join(
        get_package_share_directory('9_navigation'),
        'models',
        model_folder,
        'model.sdf'
    )
```

```python
    bridge_params = os.path.join(
        get_package_share_directory('9_navigation'),
        'config',
        model_folder+'_bridge.yaml'
    )
```

turtlebot3_burger_bridge.yaml

```yaml
# gz topic subscribed to by DiffDrive plugin
- ros_topic_name: "cmd_vel"
  gz_topic_name: "cmd_vel"
  ros_type_name: "geometry_msgs/msg/Twist" # If you use Twist, you need to change the type to Twist
  gz_type_name: "gz.msgs.Twist"
  direction: ROS_TO_GZ
```

- 수정 후 브리지가 /cmd_vel을 Twist로 구독하고, 2D Goal Pose로 지정한 목적지까지 주행

### 3.2 Costmap 확인과 파라미터 수정 (10_costmap)
- RViz에서 /global_costmap, /local_costmap의 costmap과 각 layer를 추가하고 Color Scheme을 costmap으로 설정
- Gazebo에 지도에 없는 물체를 놓으면 obstacle_layer에만 표시되고 static_layer에는 표시되지 않음
- nav2_bringup의 bringup_launch.py와 nav2_params.yaml을 10_costmap 패키지로 복사
- launch 파일의 params_file 기본값을 10_costmap 패키지의 nav2_params.yaml로 변경

bringup_launch.py

```python
    bringup_dir = get_package_share_directory('nav2_bringup')
    bringup_dir2 = get_package_share_directory('10_costmap')
    launch_dir = os.path.join(bringup_dir, 'launch')
```

```python
    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(bringup_dir2, 'config', 'nav2_params.yaml'),
        description='Full path to the ROS2 parameters file to use for all launched nodes',
    )
```

nav2_params.yaml
- local_costmap과 global_costmap의 robot_radius를 기본값 0.22 → TurtleBot3 Burger의 반지름 0.105로 변경

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      update_frequency: 5.0
      publish_frequency: 2.0
      global_frame: odom
      robot_base_frame: base_link
      rolling_window: true
      width: 3
      height: 3
      resolution: 0.05
      robot_radius: 0.105
```

```yaml
global_costmap:
  global_costmap:
    ros__parameters:
      update_frequency: 1.0
      publish_frequency: 1.0
      global_frame: map
      robot_base_frame: base_link
      robot_radius: 0.105
```

#### 결과
- 기본 robot_radius에서는 footprint가 실제 로봇보다 크게 표시되어, 로봇이 물리적으로 지나갈 수 있는 좁은 통로도 내접 장애물 구역으로 막힘
- robot_radius를 0.105로 줄이자 장애물 둘레의 내접 구역이 좁아지고 자유 공간 확대
- inflation_radius를 줄이면 팽창 구역이 좁아지고, 크게 키우면 지도 전체가 고비용 구역으로 바뀜

### 3.3 Dijkstra와 A* (algorithm/dijkstra_astar.py)
- 수업가이드의 빈칸 코드를 채워 같은 격자 지도에서 두 알고리즘 비교
- 상하좌우 이동 비용 1, A*의 휴리스틱은 맨해튼 거리

```python
import heapq
import time


# 0: 빈 공간, 1: 벽/장애물
GRID_MAP = [
    [0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    [0, 1, 1, 1, 1, 1, 1, 1, 0, 0],
    [0, 0, 0, 0, 0, 0, 0, 1, 0, 0],
    [0, 0, 1, 1, 1, 1, 0, 1, 0, 0],
    [0, 0, 1, 0, 0, 1, 0, 1, 0, 0],
    [0, 0, 1, 0, 0, 1, 0, 0, 0, 0],
    [0, 0, 1, 1, 0, 1, 1, 1, 1, 0],
    [0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
]  

# 시작 노드 Index
START = (0, 0)

# 목표 노드 Index
GOAL = (5, 4)


# 최종 결과 프린트
def draw_path(map_data, start, goal, path):
    for r in range(len(map_data)):
        row_str = ""
        for c in range(len(map_data[0])):
            if (r, c) == start: row_str += " S "        # 시작 노드
            elif (r, c) == goal: row_str += " G "       # 목표 노드
            elif (r, c) in path: row_str += " * "       # 경로
            elif map_data[r][c] == 1: row_str += " # "  # 벽
            else: row_str += " . "                      # 빈 공간
        print(row_str)


# 소요 시간 계산
def measure_time(algorithm, map_data, start, goal):
    start_time = time.perf_counter()
    _, _ = algorithm(map_data, start, goal)
    end_time = time.perf_counter()
    elapsed_time = end_time - start_time

    return elapsed_time


# Dijkstra: f(n) = g(n)


def dijkstra(map_data, start, goal):
    neighbors = [(0, 1), (0, -1), (1, 0), (-1, 0)]
    g_score = {start: 0}
    came_from = {}      # 각 노드의 확정된 부모 노드 (최종 경로 역추적 용도)
    closed_set = set()  # Closed Set (탐색이 완료된 노드 집합)
    oheap = []          # Open Set (Heap 구조로 관리)

    # 시작 노드 추가
    heapq.heappush(oheap, (g_score[start], start))

    while oheap:
        # 현재까지 이동 비용이 가장 작은 노드 선택
        current = heapq.heappop(oheap)[1]

        # 목표에 도달한 경우 경로 역추적
        if current == goal:
            data = []

            while current in came_from:
                data.append(current)
                current = came_from[current]

            data.append(start)
            return data[::-1], len(closed_set)

        # 탐색 완료(예정)인 현재 노드를 Closed Set에 추가
        closed_set.add(current)

        # 현재 노드의 주변 노드 탐색
        for i, j in neighbors:
            neighbor = current[0] + i, current[1] + j
            g_score_tmp = g_score[current] + 1

            # 맵 범위를 벗어나거나 벽인 경우 스킵
            if 0 <= neighbor[0] < len(map_data):
                if 0 <= neighbor[1] < len(map_data[0]):
                    if map_data[neighbor[0]][neighbor[1]] == 1:
                        continue
                else: continue
            else: continue

            # 이미 탐색한 노드인 경우 스킵
            if neighbor in closed_set:
                continue

            # 현재 노드의 주변 노드를 Heap에 추가
            if g_score_tmp < g_score.get(neighbor, float("inf")):
                came_from[neighbor] = current
                g_score[neighbor] = g_score_tmp
                heapq.heappush(oheap, (g_score[neighbor], neighbor))

    return False, len(closed_set)


path_D, explored_node_count_D = dijkstra(GRID_MAP, START, GOAL)


# A*: f(n) = g(n) + h(n)


def heuristic(a, b):
    # Manhattan 거리
    return abs(a[0] - b[0]) + abs(a[1] - b[1])

def astar(map_data, start, goal):
    neighbors = [(0, 1), (0, -1), (1, 0), (-1, 0)]
    g_score = {start: 0}
    f_score = {start: heuristic(start, goal)}
    came_from = {}      # 각 노드의 확정된 부모 노드 (최종 경로 역추적 용도)
    closed_set = set()  # Closed Set (탐색이 완료된 노드 집합)
    oheap = []          # Open Set (Heap 구조로 관리)

    # 시작 노드 추가
    heapq.heappush(oheap, (f_score[start], start))
    
    while oheap:
        # 현재까지 f(n) 비용이 가장 작은 노드 선택
        current = heapq.heappop(oheap)[1]

        # 목표에 도달한 경우 경로 역추적
        if current == goal:
            data = []

            while current in came_from:
                data.append(current)
                current = came_from[current]

            data.append(start)
            return data[::-1], len(closed_set)
        
        # 탐색 완료(예정)인 현재 노드를 Closed Set에 추가
        closed_set.add(current)

        # 현재 노드의 주변 노드 탐색
        for i, j in neighbors:
            neighbor = current[0] + i, current[1] + j
            g_score_tmp = g_score[current] + 1
            
            # 맵 범위를 벗어나거나 벽인 경우 스킵
            if 0 <= neighbor[0] < len(map_data):
                if 0 <= neighbor[1] < len(map_data[0]):
                    if map_data[neighbor[0]][neighbor[1]] == 1:
                        continue
                else: continue
            else: continue

            # 이미 탐색한 노드인 경우 스킵
            if neighbor in closed_set:
                continue

            # 현재 노드의 주변 노드를 Heap에 추가
            if g_score_tmp < g_score.get(neighbor, float("inf")):
                came_from[neighbor] = current
                g_score[neighbor] = g_score_tmp
                f_score[neighbor] = g_score_tmp + heuristic(neighbor, goal)
                heapq.heappush(oheap, (f_score[neighbor], neighbor))
                
    return False, len(closed_set)


path_A, explored_node_count_A = astar(GRID_MAP, START, GOAL)


print("Dijkstra Path:", path_D, "\n")
draw_path(GRID_MAP, START, GOAL, path_D)

print("A* Path:", path_A, "\n")
draw_path(GRID_MAP, START, GOAL, path_A)

print("===== Dijkstra =====")
print(f"실행 시간: {measure_time(dijkstra, GRID_MAP, START, GOAL):.8f}초")
print(f"탐색한 노드 수: {explored_node_count_D}개")

print()

print("======== A* ========")
print(f"실행 시간: {measure_time(astar, GRID_MAP, START, GOAL):.8f}초")
print(f"탐색한 노드 수: {explored_node_count_A}개")
```

#### 결과

```text
 S  .  .  .  .  .  .  .  .  . 
 *  #  #  #  #  #  #  #  .  . 
 *  *  .  .  .  .  .  #  .  . 
 .  *  #  #  #  #  .  #  .  . 
 .  *  #  .  .  #  .  #  .  . 
 .  *  #  .  G  #  .  .  .  . 
 .  *  #  #  *  #  #  #  #  . 
 .  *  *  *  *  .  .  .  .  . 

===== Dijkstra =====
탐색한 노드 수: 45개

======== A* ========
탐색한 노드 수: 32개
```

- 두 알고리즘이 같은 최단 경로 탐색
- A*는 목표 방향의 노드를 먼저 꺼내므로 Dijkstra보다 적은 노드를 탐색하고 목표에 도달

## 4. 실행 방법

```bash
# 261206의 패키지를 colcon_ws/src에 두고 빌드
cd ~/robot_navigation/colcon_ws
colcon build --symlink-install
source install/setup.bash

# 터미널 1: 커스텀 World + TurtleBot3 (6_gazebo 패키지 필요)
ros2 launch 9_navigation nav_world.launch.py

# 터미널 2: Nav2 (10_costmap의 nav2_params.yaml 사용)
ros2 launch 10_costmap bringup_launch.py map:=PATH_TO/261206/maps/custom_world.yaml use_sim_time:=true autostart:=true

# 터미널 3: RViz
rviz2 -d PATH_TO/261206/config/lecture_costmap.rviz

# Lifecycle 확인
ros2 lifecycle get /bt_navigator

# /cmd_vel 메시지 타입 확인
ros2 topic info -v /cmd_vel

# Dijkstra와 A*
python3 algorithm/dijkstra_astar.py
```

## 5. 필수 의존성
- ROS2 Jazzy, Python 3
- Gazebo, TurtleBot3 시뮬레이션 패키지(turtlebot3_gazebo), ros_gz_sim, ros_gz_bridge
- Navigation2(nav2_bringup)
- RViz2
- 6_gazebo 패키지(custom_world.world, 261205)

## 6. 파일 구조

```
261206/
├── README.md
├── algorithm/
│   └── dijkstra_astar.py
├── config/
│   ├── lecture_amcl.rviz
│   └── lecture_costmap.rviz
├── maps/
│   ├── custom_world.pgm
│   └── custom_world.yaml
├── 9_navigation/
│   ├── config/turtlebot3_burger_bridge.yaml
│   ├── launch/
│   │   ├── nav_world.launch.py
│   │   └── spawn_my_bugger.launch.py
│   ├── models/turtlebot3_burger/
│   ├── package.xml
│   └── setup.py
└── 10_costmap/
    ├── config/nav2_params.yaml
    ├── launch/bringup_launch.py
    ├── package.xml
    └── setup.py
```
