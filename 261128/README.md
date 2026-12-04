# 261128 장애물 회피 실습

ROS2에서 LiDAR와 Odometry를 이용한 장애물 회피와 모서리 탈출을 구현했습니다.

## 실습 내용

- `simple_oa.py`: 전방 0.25m 이내에 장애물이 있으면 정지하고, 좌우 평균 거리가 큰 방향으로 회전합니다.
- `simple_yaw_oa.py`: Odometry의 yaw를 이용해 장애물 회피 시 30°씩 회전합니다. `MOVE`와 `TURN` 상태로 직진과 회전을 구분합니다.
- `simple_yaw_oa_recovery.py`: 위치 정체를 감지하는 `STUCK` 상태와 후진 후 회전하는 recovery를 추가했습니다.

## 모서리 탈출

기준 위치에서 5cm 이상 이동할 때마다 기준 위치와 시각을 갱신합니다. 기준 갱신 없이 5초가 지나면 `STUCK` 상태로 전환합니다.

`STUCK`에서는 후방 거리가 0.25m보다 클 때 최대 1초 동안 0.1m/s로 후진합니다. 후방이 막히거나 유효한 거리값이 없으면 후진을 종료합니다. 이후 더 열린 방향으로 90° 회전할 목표 yaw를 설정하고, 기존 `TURN` 상태를 이용해 회전한 뒤 `MOVE`로 복귀합니다.

## 실행 방법

Gazebo에서 `/scan`과 `/odom`이 발행되는 상태로, 이 폴더에서 아래 명령 중 하나를 실행합니다. 속도 명령은 `/cmd_vel`에 `TwistStamped`로 발행합니다.

```bash
source /opt/ros/jazzy/setup.bash
python3 simple_oa.py
python3 simple_yaw_oa.py
python3 simple_yaw_oa_recovery.py
```

## 필수 의존성

- ROS2 Jazzy, Python 3
- `rclpy`, `sensor_msgs`, `geometry_msgs`, `nav_msgs`, `std_msgs`, `tf_transformations`, NumPy
