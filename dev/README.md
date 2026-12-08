# ROS2 개발 환경

Ubuntu 24.04, ROS2 Jazzy, Gazebo Harmonic을 사용한다.

## Mac

Docker Desktop을 실행한 뒤 저장소 루트에서 실행한다.

```bash
docker compose -f dev/compose.yaml up -d --build
```

[Linux 데스크톱](http://localhost:6082/vnc.html?autoconnect=true&resize=scale)을 연다. 화면은 소프트웨어로 렌더링한다.

컨테이너 터미널:

```bash
docker compose -f dev/compose.yaml exec ros bash
```

소스는 `/workspace`에 연결되고 빌드 산출물은 Docker 볼륨에 저장된다.

```bash
cd ~/robot_navigation/colcon_ws
colcon build --symlink-install --base-paths /workspace/261206
source install/setup.bash
```

기본 시뮬레이션:

```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

다른 터미널에서 `rviz2`를 실행한다. 종료는 호스트에서 `docker compose -f dev/compose.yaml down`을 실행한다. 빌드 볼륨은 유지된다.

## 수업용 Linux 노트북으로 옮기기

수업 노트북에는 Ubuntu 24.04와 ROS2 Jazzy가 필요하다. 저장소의 소스 브랜치를 가져온다.

```bash
bash dev/install-deps.sh
source /opt/ros/jazzy/setup.bash
mkdir -p ~/robot_navigation/colcon_ws/src
cd ~/robot_navigation/colcon_ws
colcon build --symlink-install --base-paths /path/to/Robotics-202035152/261206
source install/setup.bash
export TURTLEBOT3_MODEL=burger
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

`/path/to/Robotics-202035152`는 실제 체크아웃 경로로 바꾼다. `build/`, `install/`, `log/`는 장비마다 새로 생성한다. Linux에서는 Gazebo와 RViz 창을 직접 실행한다.

현재 브랜치의 `9_navigation/nav_world.launch.py`는 `6_gazebo` 패키지를 추가로 요구한다. 해당 패키지는 `feat/practice-261205` 브랜치의 `261205/6_gazebo`에 있다. 커스텀 월드를 실행할 때 함께 빌드한다.

## 근거

- 강의 원본 `수업가이드.ipynb`의 패키지 설치 목록
- [ROS2 Jazzy와 Gazebo Harmonic 호환 조합](https://gazebosim.org/docs/harmonic/ros_installation/)
- [Docker의 CPU 아키텍처별 이미지와 빌드](https://docs.docker.com/build/building/multi-platform/)

## UTM 검증 상태 (2026-12-09)

Ubuntu 24.04 ARM64와 Xfce 데스크톱 설치, 프로젝트 소스 이전을 마쳤다. ROS2는 VM에 아직 설치하지 않았다.

- VM: `/Users/Shared/AgentWorkspace/work/robotics-vm/Robotics-Jazzy.utm` (6코어, RAM 8GB, 가상 디스크 64GB).
- 기본 Metal 경로는 VirGL 하드웨어 가속을 제공하지만 OpenGL 2.1로 Gazebo Ogre2 요구사항을 충족하지 못했다.
- Apple Core OpenGL 경로는 UTM 5.0.8과 별도 설치한 5.0.9에서 기동 오류가 났다.
- Vulkan/Zink 검증은 미완료다. 설치된 ICD 파일명은 `virtio_icd.json`이며 최초 검증은 다른 파일명을 지정했다.
- `dev/install-ros.sh`는 새 Ubuntu용 ROS2 설치 스크립트다. 셸 문법만 확인했으며 VM 실행 검증은 남아 있다.

UTM 전환은 검증 중이다. 기존 Docker 구성과 데이터는 보존했다.
