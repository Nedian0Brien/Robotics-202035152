# 261128 실습 기술문서
- 일시: 2026-11-28(토), 로보틱스AI 수업 5강
- 작성자: 202035152 박민재

## 1. 수행 과정
### 진행 내용
1. 자율주행 로봇의 인지·계획·행동 구조 학습
2. GNSS, Wheel Encoder, LiDAR 센서 특성 학습
3. Euler 각과 Quaternion 비교
4. Gazebo에서 LiDAR 기반 장애물 회피 노드(simple_oa) 실행
5. Odometry의 yaw로 회전 각도를 제어하는 장애물 회피(simple_yaw_oa) 구현
6. Recovery Action으로 모서리 탈출 기능(simple_yaw_oa_recovery) 추가

## 2. 이론적 배경

### 2.1 자율주행 구조

#### 인지(Perception)
- 다양한 센서를 통한 환경 데이터 수집
- 로봇의 위치 및 주변 상태 추정
- 수집 데이터의 전처리 및 특징 추출
- 주변 환경 및 객체 정보 인식

#### 계획(Planning)
- 인지 정보를 기반으로 환경 상황 분석
- 주어진 목표에 따른 행동 계획 수립
- 목적지까지의 최적 경로 수정

#### 행동(Action)
- 계획된 경로에 따른 이동 명령 생성
- 로봇의 속도 및 방향 제어
- 주행 중 위치 및 자세 실시간 보정
- 상황 변화에 따른 로봇 동작 제어

### 2.2 센서

#### GNSS(Global Navigation Satellite System)
- 위성 신호를 이용해 절대 위치 및 속도 제공
- 장시간 사용 시 drift가 적어 전역 좌표계 기준 위치 보정에 유리
- 실내(건물, 터널, 지하 공간 등)에서는 신호 차단 및 정확도 저하

#### Wheel Encoder
- 바퀴의 회전량을 측정하여 주행 거리 및 차량 속도 추정
- 저속 주행에서도 비교적 안정적인 차량 이동 정보 제공
- 타이어 슬립이나 미끄러짐 발생 시 누적 오차 증가

#### LiDAR(Light Detection and Ranging)
- 레이저 기반 거리 측정
- 360도 스캔 기법
- 데이터 구조: 최소 각도, 최대 각도, 최소 거리, 최대 거리, 측정 개수, 해상도, 회전 주기, 샘플링 주기, 측정값(거리), 측정값(강도)

### 2.3 Euler vs Quaternion
- Euler: (roll, pitch, yaw)
  - 롤, 피치, 요를 적용하는 순서가 중요 → 같은 조합도 순서가 달라지면 다른 회전
  - 짐벌 락: 특정 방향에서 두 축이 겹쳐 3축 자유도 중 하나를 상실
- Quaternion: (x, y, z, w)
  - x, y, z: 벡터, w: 회전량
  - (0, 0, 0, 1) → 회전하지 않은 상태
  - 짐벌 락 문제 때문에 오일러가 아닌 쿼터니언 사용

### 2.4 Recovery Action
- 로봇이 특정 상황에서 교착상태에 빠졌을 때, 해당 상태를 빠져나오는 탈출 기제
- 뒤로 빠져나오기 등 다양한 방법 존재
- 로봇 시스템에서는 탈출 기제를 포함하는 것이 중요

## 3. 실습

### 3.1 기본 장애물 회피 (simple_oa.py)
- /scan의 전방 좌우 거리로 직진과 제자리 회전 결정, /cmd_vel에 TwistStamped 발행

```python
import statistics
import math
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import numpy as np



class SimpleObstacleAvoider(Node):
    def __init__(self):
        super().__init__('simple_obstacle_avoider')

        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)

        self.front_threshold = 0.25
        self.linear_speed = 0.2
        self.angular_speed = 0.5

    def scan_callback(self, scan: LaserScan):
        left_vals = [distance for distance in scan.ranges[:31] if math.isfinite(distance)]
        left_avg = statistics.mean(left_vals) if left_vals else 0.0

        right_vals = [distance for distance in scan.ranges[-30:] if math.isfinite(distance)]
        right_avg = statistics.mean(right_vals) if right_vals else 0.0

        front_vals = left_vals + right_vals
        front_min = min(front_vals) if front_vals else float('inf')

        ts = TwistStamped()

        if front_min > self.front_threshold:
            ts.twist.linear.x = self.linear_speed
            ts.twist.angular.z = 0.0
        else:
            ts.twist.linear.x = 0.0
            ts.twist.angular.z = self.angular_speed if left_avg > right_avg else -self.angular_speed

        self.cmd_pub.publish(ts)  # 값이 설정된 TwistStamped 메세지를 Publish


def main():
    rclpy.init()
    node = SimpleObstacleAvoider()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

### 3.2 yaw 기반 장애물 회피 (simple_yaw_oa.py)
- /odom의 Quaternion을 yaw로 변환해, 장애물 앞에서 정해진 각도만큼만 회전
- MOVE, TURN 두 상태로 직진과 회전 구분

```python
import math
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from tf_transformations import euler_from_quaternion


class SimpleYawObstacleAvoider(Node):
    def __init__(self):
        super().__init__('simple_yaw_obstacle_avoider')

        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        self.state = "MOVE"

        self.front_threshold = 0.25
        self.linear_speed = 0.2
        self.angular_speed = 0.5
        
        self.current_yaw = 0.0
        self.target_yaw = 0.0
        self.yaw_tolerance = 0.05
        self.rotation_angle = math.pi / 6

    def odom_callback(self, msg: Odometry):
        q = msg.pose.pose.orientation
        quat = [q.x, q.y, q.z, q.w]
        _, _, self.current_yaw = euler_from_quaternion(quat)

    def scan_callback(self, scan: LaserScan):
        left_vals = [distance for distance in scan.ranges[:31] if math.isfinite(distance)]
        left_avg = sum(left_vals) / len(left_vals) if left_vals else 0.0

        right_vals = [distance for distance in scan.ranges[-30:] if math.isfinite(distance)]
        right_avg = sum(right_vals) / len(right_vals) if right_vals else 0.0

        front_vals = left_vals + right_vals
        front_min = min(front_vals) if front_vals else float('inf')

        ts = TwistStamped()

        if self.state == "TURN":
            angle_diff = self.normalize_angle(self.target_yaw - self.current_yaw)

            if abs(angle_diff) > self.yaw_tolerance:
                ts.twist.linear.x = 0.0
                ts.twist.angular.z = self.angular_speed * (1.0 if angle_diff > 0 else -1.0)
            else:
                self.state = "MOVE"

        else:
            if front_min > self.front_threshold:
                ts.twist.linear.x = self.linear_speed
                ts.twist.angular.z = 0.0
            else:
                self.state = "TURN"

                turn_dir = 1 if left_avg > right_avg else -1
                self.target_yaw = self.normalize_angle(self.current_yaw + turn_dir * self.rotation_angle)

                ts.twist.linear.x = 0.0
                ts.twist.angular.z = self.angular_speed * turn_dir

        self.cmd_pub.publish(ts)  # 값이 설정된 TwistStamped 메세지를 Publish

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))


def main():
    rclpy.init()
    node = SimpleYawObstacleAvoider()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

### 3.3 모서리 탈출 (simple_yaw_oa_recovery.py)
- simple_yaw_oa에 위치 정체를 감지하는 STUCK 상태와 후진 후 회전하는 Recovery Action 추가

```python
import math
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from tf_transformations import euler_from_quaternion


class SimpleYawObstacleAvoider(Node):
    def __init__(self):
        super().__init__('simple_yaw_obstacle_avoider')

        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        self.state = "MOVE"

        self.front_threshold = 0.25
        self.linear_speed = 0.2
        self.angular_speed = 0.5
        
        self.current_yaw = 0.0
        self.target_yaw = 0.0
        self.yaw_tolerance = 0.05
        self.rotation_angle = math.pi / 6

        self.progress_position = (0.0, 0.0)
        self.progress_time = None
        self.current_time = None
        self.recovery_start = 0.0

    def odom_callback(self, msg: Odometry):
        q = msg.pose.pose.orientation
        quat = [q.x, q.y, q.z, q.w]
        _, _, self.current_yaw = euler_from_quaternion(quat)
        self.current_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if self.state == "STUCK":
            return

        position = msg.pose.pose.position
        dx = position.x - self.progress_position[0]
        dy = position.y - self.progress_position[1]

        if self.progress_time is None or dx * dx + dy * dy >= 0.05 ** 2:
            self.progress_position = (position.x, position.y)
            self.progress_time = self.current_time
        elif self.current_time - self.progress_time >= 5.0:
            self.state = "STUCK"
            self.recovery_start = self.current_time

    def scan_callback(self, scan: LaserScan):
        left_vals = [distance for distance in scan.ranges[:31] if math.isfinite(distance)]
        left_avg = sum(left_vals) / len(left_vals) if left_vals else 0.0

        right_vals = [distance for distance in scan.ranges[-30:] if math.isfinite(distance)]
        right_avg = sum(right_vals) / len(right_vals) if right_vals else 0.0

        front_vals = left_vals + right_vals
        front_min = min(front_vals) if front_vals else float('inf')

        ts = TwistStamped()

        if self.current_time is None:
            self.cmd_pub.publish(ts)
            return

        if self.state == "STUCK":
            rear_vals = [distance for distance in scan.ranges[150:211] if math.isfinite(distance)]
            rear_min = min(rear_vals) if rear_vals else 0.0

            if self.current_time - self.recovery_start < 1.0 and rear_min > self.front_threshold:
                ts.twist.linear.x = -self.linear_speed / 2
            else:
                turn_dir = 1 if left_avg > right_avg else -1
                self.target_yaw = self.normalize_angle(self.current_yaw + turn_dir * math.pi / 2)
                self.state = "TURN"
                self.progress_time = None  # 탈출 회전에 시간을 주기 위해 정체 기준을 초기화함

        elif self.state == "TURN":
            angle_diff = self.normalize_angle(self.target_yaw - self.current_yaw)

            if abs(angle_diff) > self.yaw_tolerance:
                ts.twist.linear.x = 0.0
                ts.twist.angular.z = self.angular_speed * (1.0 if angle_diff > 0 else -1.0)
            else:
                self.state = "MOVE"

        else:
            if front_min > self.front_threshold:
                ts.twist.linear.x = self.linear_speed
                ts.twist.angular.z = 0.0
            else:
                self.state = "TURN"

                turn_dir = 1 if left_avg > right_avg else -1
                self.target_yaw = self.normalize_angle(self.current_yaw + turn_dir * self.rotation_angle)

                ts.twist.linear.x = 0.0
                ts.twist.angular.z = self.angular_speed * turn_dir

        self.cmd_pub.publish(ts)

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))


def main():
    rclpy.init()
    node = SimpleYawObstacleAvoider()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

## 4. 실행 방법

```bash
# Gazebo에서 TurtleBot3(burger) 월드를 실행한 상태에서, 261128 폴더에서 실습 노드 하나 실행
source /opt/ros/jazzy/setup.bash
python3 simple_oa.py
python3 simple_yaw_oa.py
python3 simple_yaw_oa_recovery.py
```

## 5. 필수 의존성
- ROS2 Jazzy, Python 3
- Gazebo, TurtleBot3 시뮬레이션 패키지(turtlebot3_gazebo)
- rclpy, sensor_msgs, geometry_msgs, nav_msgs
- tf_transformations (simple_yaw_oa, simple_yaw_oa_recovery)
- NumPy (simple_oa)

## 6. 파일 구조

```
261128/
├── README.md
├── simple_oa.py
├── simple_yaw_oa.py
└── simple_yaw_oa_recovery.py
```
