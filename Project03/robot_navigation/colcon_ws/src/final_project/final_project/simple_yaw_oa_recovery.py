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
