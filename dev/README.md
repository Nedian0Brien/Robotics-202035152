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

## Mac 네이티브 (Apple Silicon)

RoboStack(conda 기반 ROS 배포판)의 ROS2 Jazzy를 `pixi`로 설치한다. 시스템과 분리된 `dev/mac/.pixi/`에 설치되며 약 6GB를 사용한다. Gazebo가 맥 GPU로 직접 그린다.

```bash
brew install pixi
cd dev/mac && pixi install
```

빌드:

```bash
mkdir -p ~/robot_navigation/colcon_ws && cd ~/robot_navigation/colcon_ws
pixi run --manifest-path /path/to/Robotics-202035152/dev/mac/pixi.toml \
    colcon build --symlink-install --base-paths /path/to/Robotics-202035152/261206
```

터미널마다 환경에 들어간 뒤 실행한다.

```bash
pixi shell --manifest-path /path/to/Robotics-202035152/dev/mac/pixi.toml
source ~/robot_navigation/colcon_ws/install/setup.bash
export TURTLEBOT3_MODEL=burger
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

- `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`가 필요하다. 기본 Fast DDS에서는 `ros2 topic list`와 `topic hz`가 브리지 토픽을 찾지 못했다.
- `libabseil`은 RoboStack의 `ros_gz_bridge` 빌드에 맞춰 `20260526`으로 고정했다. 최신 버전에서는 브리지가 `libabsl_hash.2605` 누락으로 종료된다.
- 확인 결과(2026-12-09, M4 Max): TurtleBot3 월드 실시간 대비 0.95, `/scan` 4.9Hz, `/odom` 49Hz, 0.1m/s 전진 명령 후 TF 0.51m 이동.
- Gazebo GUI와 RViz(`turtlebot3_gazebo/rviz/tb3_gazebo.rviz`)를 함께 띄워도 비정상 종료 없이 실시간 대비 0.95~1.0을 유지했다. RViz는 OpenGL 2.1로 실행된다. 창 화면은 아직 확인하지 못했다.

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

Ubuntu 24.04 ARM64 VM에 Xfce 데스크톱, ROS2 Jazzy(`dev/install-ros.sh`)를 설치하고 `261206` 패키지 빌드까지 확인했다. Gazebo GUI는 아래 이유로 실행되지 않는다. 개발 환경은 Docker 구성을 유지한다.

- VM: `/Users/Shared/AgentWorkspace/work/robotics-vm/Robotics-Jazzy.utm` (UTM 5.0.9, 6코어, RAM 8GB, 디스크 64GB, 디스플레이 `virtio-gpu-gl-pci`).
- VirGL(Metal): 하드웨어 가속이지만 OpenGL 2.1. Ogre2가 `OpenGL 3.3 is not supported`로 창 생성 실패.
- Venus Vulkan: `Virtio-GPU Venus (Apple M4 Max)` 인식, `vkcube` 창 출력 성공. Zink OpenGL은 3.1까지이고 X11에서는 EGL 초기화 실패.
- Gazebo Vulkan 백엔드(`--render-engine-api-backend vulkan`): ROS 배포 `RenderSystem_Vulkan.so`가 glslang 심볼을 찾지 못함. 정적 라이브러리로 만든 임시 공유 라이브러리를 미리 올리면 장치 생성 후 `Hlms::createDatablock`에서 GUI 비정상 종료.
- 소프트웨어 렌더링(`LIBGL_ALWAYS_SOFTWARE=1`): llvmpipe는 OpenGL 4.5를 제공하지만, Ogre GL3Plus의 EGL 장치 초기화(`driCreateNewScreen3`)에서 GUI 비정상 종료. `/dev/dri`가 없는 Docker에서는 이 경로를 타지 않는다.
- Apple Core OpenGL 경로는 UTM 5.0.8과 5.0.9 모두 셰이더 컴파일 오류로 VM 기동 실패.
