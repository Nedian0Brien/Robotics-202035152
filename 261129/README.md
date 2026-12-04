# 261129 실습 기술문서
- 일시: 2026-11-29(일), 로보틱스AI 수업 6강
- 작성자: 202035152 박민재

## 1. 수행 과정
### 진행 내용
1. TF 개념, Static TF와 Dynamic TF, Broadcaster와 Listener 학습
2. tf_static, tf_dynamic 노드로 가상 좌표계 발행
3. tf_listener 노드로 좌표계 간 점 변환
4. lidar_mapper 노드로 LiDAR 점을 odom 좌표계로 변환해 RViz에 표시
5. view_frames로 TurtleBot3의 TF 트리 확인
6. SLAM, Localization, Scan Matching, Kalman Filter, Particle Filter, AMCL 학습

## 2. 이론적 배경

### 2.1 TF(Transform)
- 좌표계 변환 관리 시스템
- Parent Frame: 기준 좌표계
- Child Frame: 부모 기준 위치/회전
- 센서 위치, 로봇 바퀴 위치, 몸통 중앙 위치와 그 사이의 관계를 알아야 하므로 로보틱스 전반에 항상 사용

### 2.2 Static TF vs Dynamic TF
- Static TF
  - 고정된 관계 정의: 움직여도 서로 간의 위치가 변하지 않는 고정된 부품 간의 관계
  - 낮은 네트워크 부하: 최초 실행 시 한 번만 broadcast
- Dynamic TF
  - 실시간 위치 추적: 시간에 따라 변하는 위치 관계
  - 지속적인 데이터 스트리밍: 고주파수로 끊임없이 데이터를 발행하고 업데이트

### 2.3 Broadcaster vs Listener
- Broadcaster
  - 좌표계 정보 발행: 각 링크 간의 상대적 위치를 실시간으로 broadcast
  - 동적/정적 변환 관리: Dynamic TF와 Static TF를 나누어 전송
- Listener
  - 좌표계 정보 수집: 네트워크로 broadcast된 TF 데이터를 수신해 메모리 버퍼에 저장
  - 좌표 변환 계산: 특정 시점의 두 좌표계 간 위치 관계를 계산해 기준 좌표계로 변환

### 2.4 SLAM(Simultaneous Localization And Mapping)
- 위치 추정과 지도 작성을 동시에 수행
- 정확한 위치가 있어야 지도가 정확하고, 지도가 있어야 위치를 정확하게 추정 가능
- 이동하면서 지도를 작성하는 동시에 자기 위치 보정
- Input: 카메라, LiDAR, IMU Orientation, 바퀴 Encoder, GNSS
- Output: Map(2D map, Point Cloud, Mesh, Topology), Robot pose

### 2.5 SLAM 실행 방식
- Online SLAM
  - 실시간 센서 처리, 현실 시간에 맞춰 실행
  - 직접 주행하며 SLAM
- Offline SLAM
  - 저장된 로그 파일을 읽어 CPU 성능에 맞춰 실행
  - 데이터 수집 후 고품질 지도 생성
- 비동기(Async) SLAM
  - scan이 들어오면 바로 처리
  - 이동 중 mapping이 자연스러워 로봇 이동 중 실시간 SLAM에 적합
  - Noisy 환경에서 지도 안정성 저하
- 동기(Sync) SLAM
  - scan을 buffer에 쌓아 두었다가 optimization step 실행 시점이나 일정량이 쌓였을 때 처리
  - 더 정리된 지도, 실시간 반응성 저하
- 실습의 자율주행용 SLAM은 온라인·비동기 SLAM

### 2.6 Localization
- 로봇이 지도 위에서 자신의 위치와 각도(x, y, θ)를 추정하는 문제
- position + orientation = 로봇의 pose
- 지도 작성에는 위치 정보가, 위치 추정에는 지도가 필요
- Kidnapped Robot Problem: 누군가 로봇을 들어 옮긴 경우, 로봇에게는 순간이동과 같은 상황

### 2.7 Measurement-Only Estimation
- IMU
  - 선형 가속도, 각속도, 절대 방위로 위치 추정
  - 주로 각속도 사용
- Wheel Encoder
  - Encoder Pulse Count → 바퀴 이동 거리 → 로봇 이동 거리, 로봇 회전 각도
  - 차동 구동 로봇(Differential Drive Robot)에 사용
- LiDAR
  - Range로 상대 위치(Odometry) 추정
  - Scan-to-Scan Matching: 현재와 과거 laser scan 비교(LiDAR Odometry)
  - Scan-to-Map Matching: 현재 laser scan과 지도 비교(Localization)
- ICP(Iterative Closest Point)
  - 두 Point Cloud 간 위치 정합
  - 각 Point의 Closest Point 대응 관계 탐색
  - Rotation과 Translation 반복 계산, 오차 최소화·수렴 시 종료
  - 복도 같은 구조, 대칭 구조에 취약

### 2.8 Kalman Filter
- Localization, Tracking에 사용
- Previous State + Current Measurement = Current State
- Prediction Step과 Update Step 반복
- 장점
  - 과거 State를 함께 사용해 높은 정확도
  - 센서 노이즈 배제
- 단점
  - 선형·가우시안 상태 추정 문제에 국한
  - 초기값이 없으면 매우 불안정
  - 1개 위치만 예측 → 현실에서는 여러 위치 가능성이 있어 확률론적 예측 필요
  - 시뮬레이션에서는 괜찮지만 현실에서 문제 발생

### 2.9 결정론적 추정 vs 확률론적 추정
- 결정론적(Deterministic)
  - 1개 위치만 예측
  - 유사한·대칭 구조에 취약
- 확률론적(Stochastic)
  - 확률 모델(분포)을 사용해 pose 추론
  - 유사한·대칭 구조의 가능성을 열어 둠

### 2.10 Particle Filter
- 몬테카를로 추정법: 랜덤 샘플을 많이 뽑아 확률을 근사
- 샘플이 많을수록 실제 값으로 수렴, 오차 감소
- Resampling Step: 다음 라운드에서 n개 샘플을 중복을 허용해 추출
- Resampling 문제점
  - 다양성 저하: 좋은 Particle만 계속 복제
  - Local minima에 갇힘
- 해결책
  - 샘플 수 증가
  - Jitter: 복제 후 노이즈 추가
  - Systematic Resampling: CDF 구간별로 선택
  - Adaptive Resampling: ESS가 낮을 때만 Resampling
- 최종 위치 추정: MAP(Maximum a Posteriori)

### 2.11 AMCL(Adaptive Monte Carlo Localization)
- 고정되지 않은 파티클 수
  - 로봇 위치 확실 → 다운샘플
  - 로봇 위치 불확실 → 기존 샘플에 더해 지도 전체에 추가 생성
- 고정되지 않은 리샘플링 주기: ESS 기반 Adaptive Resampling

## 3. 실습

### 3.1 Static TF 발행 (tf_static.py)
- StaticTransformBroadcaster로 hello_base_link 아래 hello_laser, hello_imu 좌표계를 한 번 발행
- 회전은 쿼터니언 (0, 0, 0, 1)로 회전 없음

```python
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped # 메시지 타입 import
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

class StaticFramePublisher(Node): 
    def __init__(self):
        super().__init__('static_tf_broadcaster') # 노드 이름 설정
        self.broadcaster = StaticTransformBroadcaster(self) # broadcaster 생성
        
        tf1 = TransformStamped()
        tf1.header.stamp = self.get_clock().now().to_msg() # 현재 시간으로 stamp 설정
        tf1.header.frame_id = 'hello_base_link' # 임의로 이름 설정 - base_link = 로봇의 중앙
        tf1.child_frame_id = 'hello_laser' 

        # 좌표 이동
        tf1.transform.translation.x = 0.2
        tf1.transform.translation.y = 0.3
        tf1.transform.translation.z = 1.0

        # 회전 
        tf1.transform.rotation.x = 0.0
        tf1.transform.rotation.y = 0.0
        tf1.transform.rotation.z = 0.0
        tf1.transform.rotation.w = 1.0
        # 회전 없음(0,0,0,1) 상태

        self.broadcaster.sendTransform(tf1) # 브로드캐스터가 TF 방송

        tf2 = TransformStamped()
        tf2.header.stamp = self.get_clock().now().to_msg()
        tf2.header.frame_id = 'hello_base_link'
        tf2.child_frame_id = 'hello_imu'
        
        tf2.transform.translation.x = 0.0
        tf2.transform.translation.y = 0.0
        tf2.transform.translation.z = -1.0

        tf2.transform.rotation.x = 0.0
        tf2.transform.rotation.y = 0.0
        tf2.transform.rotation.z = 0.0
        tf2.transform.rotation.w = 1.0

        self.broadcaster.sendTransform(tf2)

def main():
    rclpy.init()
    node = StaticFramePublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

### 3.2 Dynamic TF 발행 (tf_dynamic.py)
- 타이머마다 hello_odom 기준 hello_base_link 위치를 원 궤도를 따라 갱신해 발행

```python
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
import math

class DynamicFramePublisher(Node):
    def __init__(self):
        super().__init__('dynamic_tf_broadcaster')
        self.broadcaster = TransformBroadcaster(self)
        self.timer = self.create_timer(0.1, self.publish_tf)
        self.angle = 0.0

    def publish_tf(self):
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = 'hello_odom'
        tf.child_frame_id = 'hello_base_link'

        tf.transform.translation.x = math.cos(self.angle)
        tf.transform.translation.y = math.sin(self.angle)
        tf.transform.translation.z = 0.0

        tf.transform.rotation.x = 0.0
        tf.transform.rotation.y = 0.0
        tf.transform.rotation.z = 0.0
        tf.transform.rotation.w = 1.0

        self.broadcaster.sendTransform(tf)
        self.angle += 0.05

def main():
    rclpy.init()
    node = DynamicFramePublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

### 3.3 TF Listener (tf_listener.py)
- Buffer와 TransformListener로 수신한 TF를 저장하고, hello_base_link 원점을 hello_laser 좌표계로 변환해 주기적으로 출력
- TF가 아직 없을 때는 경고만 출력하고 다음 주기에 재시도

```python
import rclpy
from rclpy.node import Node
from tf2_geometry_msgs import PointStamped
import tf2_ros

class TFListener(Node):
    def __init__(self):
        super().__init__('tf_listener')

        self.tf_buffer = tf2_ros.Buffer() # 메모리 공간 - 수첩처럼 사용
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.timer = self.create_timer(0.5, self.lookup_tf)

    def lookup_tf(self):
        point = PointStamped()
        point.header.frame_id = 'hello_base_link'
        # point.header.frame_id = 'hello_laser'
        # point.header.frame_id = 'hello_base_link'
        point.header.stamp = rclpy.time.Time()
        point.point.x = 0.0
        point.point.y = 0.0
        point.point.z = 0.0

        try:
            transformed = self.tf_buffer.transform(point, 'hello_laser')
            # transformed = self.tf_buffer.transform(point, 'hello_base_link')
            # transformed = self.tf_buffer.transform(point, 'hello_odom')

            self.get_logger().info(f"TF point: x={transformed.point.x:.2f}, y={transformed.point.y:.2f}, z={transformed.point.z:.2f}")

        except Exception as e:
            self.get_logger().warn(f"TF not ready: {e}")

def main():
    rclpy.init()
    node = TFListener()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

### 3.4 LiDAR 점 지도 (lidar_mapper.py)
- /scan의 거리·각도를 LiDAR 좌표계의 x, y로 변환
- TF로 odom 좌표계에 변환해 누적하고, 최근 점들을 MarkerArray로 /lidar_points에 발행해 RViz에 표시

```python
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_geometry_msgs import PointStamped
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros
from rclpy.duration import Duration
import math


class LidarMapper(Node):
    def __init__(self):
        super().__init__('lidar_mapper')

        self.sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/lidar_points', 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.points = []

    def scan_callback(self, msg: LaserScan):
        try:
            for i, r in enumerate(msg.ranges):
                if not (msg.range_min < r < msg.range_max):
                    continue

                angle = msg.angle_min + i * msg.angle_increment

                # 라이다 좌표계 기준 점
                p = PointStamped()
                p.header.frame_id = msg.header.frame_id
                p.header.stamp = rclpy.time.Time().to_msg()  # 가장 최신 TF 사용
                p.point.x = r * math.cos(angle)
                p.point.y = r * math.sin(angle)

                # odom 좌표계로 변환해 누적
                self.points.append(self.tf_buffer.transform(p, "odom").point)
        except Exception as e:
            self.get_logger().warn(f"TF not ready: {e}")
            return

        self.publish_markers()

    def publish_markers(self):
        marker_array = MarkerArray()

        for i, p in enumerate(self.points[-2000:]):

            marker = Marker()
            marker.header.frame_id = "odom"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "lidar_points"
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD

            marker.pose.position.x = p.x
            marker.pose.position.y = p.y
            marker.pose.position.z = 0.0

            marker.scale.x = 0.05
            marker.scale.y = 0.05
            marker.scale.z = 0.05

            marker.color.a = 1.0
            marker.color.r = 1.0
            marker.color.g = 0.2
            marker.color.b = 0.2

            marker_array.markers.append(marker)

        self.marker_pub.publish(marker_array)


def main():
    rclpy.init()
    node = LidarMapper()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

### 3.5 TF 트리 확인
- Gazebo에서 TurtleBot3 실행 중 view_frames로 생성한 TF 트리: [frames_2026-11-29_16.24.05.pdf](frames_2026-11-29_16.24.05.pdf)
- map → odom → base_footprint → base_link 아래로 바퀴, LiDAR, IMU 링크가 연결된 구조

## 4. 실행 방법

```bash
source /opt/ros/jazzy/setup.bash
cd 261129/4_transform

# 가상 TF 실습 (터미널 각각)
python3 tf_static.py
python3 tf_dynamic.py
python3 tf_listener.py

# LiDAR 점 지도: Gazebo에서 TurtleBot3(burger) 월드를 실행한 상태에서
python3 lidar_mapper.py
rviz2    # Fixed Frame odom, MarkerArray 토픽 /lidar_points 추가

# TF 트리 PDF 생성
ros2 run tf2_tools view_frames
```

## 5. 필수 의존성
- ROS2 Jazzy, Python 3
- Gazebo, TurtleBot3 시뮬레이션 패키지(turtlebot3_gazebo)
- rclpy, geometry_msgs, sensor_msgs, visualization_msgs
- tf2_ros, tf2_geometry_msgs, tf2_tools
- RViz2

## 6. 파일 구조

```
261129/
├── README.md
├── frames_2026-11-29_16.24.05.pdf
└── 4_transform/
    ├── __init__.py
    ├── tf_static.py
    ├── tf_dynamic.py
    ├── tf_listener.py
    └── lidar_mapper.py
```
