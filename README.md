<p align="center"><img src=".github/readme/cover.jpg" width="100%"></p>

# 로봇 자율주행: 고수준 판단과 저수준 제어
- 이름: 박민재
- 학번: 202035152
- 기간: 2026-11-14 ~ 2026-12-13, AI 부트캠프 로보틱스AI 과정
- 강의 레포: [kyu-rae-kim/GachonUniv-Robotics](https://github.com/kyu-rae-kim/GachonUniv-Robotics)

> 임베디드 기초에서 출발해 ROS2, SLAM, Nav2, Behavior Tree를 차례로 익히고, ESP32 기반 4륜 로봇에서 Gazebo와 같은 자율주행 파이프라인을 실행했습니다.

<p align="center">
<img src="Project03/docs/images/robot.jpg" width="40.9%">
<img src=".github/readme/hero_gazebo.jpg" width="27.2%">
<img src=".github/readme/hero_rviz.jpg" width="26.9%">
</p>

## 과정 흐름

```mermaid
flowchart LR
  subgraph LOW[저수준 제어 · ESP32]
    direction TB
    E1[임베디드 기초<br>GPIO · PWM] --> E2[센서 통신<br>IMU · LiDAR] --> P1[프로젝트 #1<br>장애물 회피]
  end
  subgraph HIGH[고수준 판단 · ROS2]
    direction TB
    R1[ROS2 통신<br>Topic · Service] --> R2[Gazebo · TF] --> R3[SLAM · AMCL<br>센서 퓨전] --> R4[Nav2 · Costmap<br>MPPI] --> P2[프로젝트 #2<br>BT 실패 복구]
  end
  F[최종 프로젝트<br>실물 자율주행]
  LOW -- micro-ROS --- HIGH
  LOW --> F
  HIGH --> F
  classDef low fill:#eef3f1,stroke:#5b7d72,color:#24332e
  classDef high fill:#eef0f6,stroke:#5d6a8c,color:#262c3d
  classDef proj fill:#ffffff,stroke:#3d4450,stroke-width:2px,color:#1d2128
  classDef final fill:#2f3640,stroke:#2f3640,color:#ffffff
  class E1,E2 low
  class R1,R2,R3,R4 high
  class P1,P2 proj
  class F final
  style LOW fill:#f8faf9,stroke:#c5d2cd
  style HIGH fill:#f8f9fb,stroke:#c7cdda
```

- 저수준: ESP32에서 센서를 읽고 모터를 직접 제어하는 흐름
- 고수준: ROS2 위에서 지도를 만들고 경로를 계획하고 실패에서 복구하는 흐름
- 최종 프로젝트에서 두 흐름을 micro-ROS로 연결해, 고수준 판단이 실제 로봇의 모터 제어까지 이어지도록 구성

## 프로젝트

### [최종 프로젝트](Project03/README.md)

<p align="center">
<a href="Project03/README.md"><img src="Project03/docs/images/slide_01_cover.jpg" width="100%"></a>
</p>

- 장애물 회피, SLAM, Nav2, Behavior Tree를 ROS2 패키지 final_project 하나로 통합
- Gazebo가 만들던 /scan, /odom, TF를 ESP32 펌웨어와 PC 노드가 대신 만들도록 ROS2-MCU 파이프라인 설계
- ESP32 FreeRTOS에서 바퀴 제어, LiDAR 수신, micro-ROS 통신을 우선순위가 다른 task로 분리
- 실제 로봇에서 SLAM으로 지도를 그리며 Nav2 Goal로 자율주행
- 발표 자료: [Project03/docs/final_project.pdf](Project03/docs/final_project.pdf)

<p align="center">
<a href="Project03/docs/final_project.pdf"><img src="Project03/docs/images/slide_05_narrow_nav.jpg" width="32%"></a>
<a href="Project03/docs/final_project.pdf"><img src="Project03/docs/images/slide_07_costmap_resolution.jpg" width="32%"></a>
<a href="Project03/docs/final_project.pdf"><img src="Project03/docs/images/slide_09_bt_recovery.jpg" width="32%"></a>
</p>

### [프로젝트 #2 Behavior Tree](Project03/README.md#5-프로젝트-2-behavior-tree)

<p align="center">
<a href="Project03/README.md#5-프로젝트-2-behavior-tree"><img src="Project03/docs/images/poster_p4_bt_recovery.jpg" width="80%"></a>
</p>

- RViz에서 Initial Pose를 틀리게 주어 위치 추정 실패를 재현
- 실패한 서버의 오류 코드로 원인을 나누고, 위치 오류가 의심되면 AMCL 전역 재측위부터 하도록 Nav2 BT(nav_to.xml)를 다시 설계
- 기본 BT가 주행을 포기한 조건에서 재측위 후 목표 도착

### [프로젝트 #1 LiDAR 장애물 회피](Project01/README.md)

<p align="center">
<a href="Project01/README.md"><img src="Project01/images/project01_thumbnail.jpg" width="80%"></a>
</p>

- ESP32에 연결한 LiDAR 스캔만으로 4륜 로봇이 벽과 장애물을 피해 주행
- 차체 크기와 정지 후 밀림 거리를 직접 재서 정지 거리 결정
- 전진, 회전, 후진 세 상태를 오가는 상태 머신으로 주행 제어

## 회차별 실습

### [261114 임베디드 기초와 개발 환경](261114/README.md)
- 로보틱스 모델의 고수준·저수준 구조, MCU와 ESP32
- 수업 장비 개발 환경 구축
- TinkerCAD Uno LED 점멸

### [261115 GPIO, ADC, PWM과 서보모터](261115/README.md)
<img src="261115/led_tinkerCAD/led_brightness.png" width="45%">

- 레지스터, 풀업·풀다운 저항, 시리얼 통신, ADC와 PWM
- TinkerCAD 버튼 LED 토글, 가변저항 LED 밝기 조절
- ESP32 서보모터 와이퍼, 가변저항 서보모터 제어

### [261121 센서 통신과 ROS2 토픽](261121/README.md)
- 로봇에 LiDAR 설치, ESP32로 IMU(MPU6050)와 LiDAR 테스트
- UART, I2C 통신 프로토콜
- ROS2 개발 환경(Cyclone DDS, ROS_DOMAIN_ID)과 talker·listener 토픽 통신

### [261122 Launch, Service, 사용자 정의 인터페이스](261122/README.md)
- launch 파일로 publisher·processor·subscriber 노드 실행
- custom_interfaces에 메시지와 서비스 정의
- AddTwoInts 서비스, 도착 자세를 계산하는 MoveRobot 서비스

### [261128 Gazebo LiDAR 장애물 회피](261128/README.md)
- 자율주행 로봇의 인지·계획·행동 구조, Euler 각과 Quaternion
- Gazebo에서 LiDAR 장애물 회피 노드 실행
- Odometry yaw로 회전 각도를 제어하는 장애물 회피와 모서리 탈출 Recovery 구현 (최종 프로젝트 맵핑 노드의 출발점)

### [261129 TF와 좌표 변환](261129/README.md)
- Static TF, Dynamic TF, Broadcaster와 Listener
- LiDAR 점을 odom 좌표계로 변환해 RViz에 표시
- TurtleBot3 TF 트리, Particle Filter와 AMCL

### [261205 SLAM, AMCL, 센서 퓨전](261205/README.md)
<img src="261205/pictures/map_topic.png" width="45%">

- SLAM Toolbox로 지도 작성, 저장한 지도에서 AMCL 위치 추정
- LiDAR 노이즈 설정, EKF로 Encoder와 IMU 융합
- 커스텀 World와 모델·브리지·SLAM·EKF 설정을 패키지 안에서 관리

### [261206 Nav2, Costmap, 경로 탐색](261206/README.md)
- Nav2 bringup, /cmd_vel 메시지 타입 불일치 수정, 2D Goal Pose 자율주행
- Global·Local Costmap 확인, nav2_params.yaml로 로봇 반지름 조정
- Dijkstra와 A* 경로 탐색 구현과 탐색 노드 수 비교

## 저장소 구성

```text
Robotics-202035152/
├── 261114 … 261206/      회차별 실습 결과물과 기술문서
├── Project01/            프로젝트 #1 LiDAR 장애물 회피
├── Project03/            최종 프로젝트 (프로젝트 #2 Behavior Tree 포함)
│   ├── README.md
│   ├── docs/             발표 자료, 그림, 시연 영상
│   └── robot_navigation/ ROS2 패키지, ESP32 펌웨어, 스크립트
└── dev/                  Docker와 Mac 네이티브 ROS2 개발 환경
```

## 개발 환경
- 수업 장비: Ubuntu 24.04, ROS2 Jazzy, Gazebo Harmonic, ESP-IDF v5.5.5
- Mac에서는 Docker 컨테이너 또는 pixi 기반 네이티브 환경으로 같은 패키지를 빌드하고 실행
- 설치와 실행 방법: [dev/README.md](dev/README.md)
