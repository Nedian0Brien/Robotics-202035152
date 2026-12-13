from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster


class OdomDynamicTf(Node):
    """ESP32가 보낸 /odom을 받아 odom -> base_footprint TF로 방송한다.

    Odometry 메시지에는 부모 프레임(header.frame_id = odom)과
    자식 프레임(child_frame_id = base_footprint), 그리고 로봇의 위치·자세가
    이미 들어 있다. micro-ROS 쪽에서는 TF를 직접 방송하지 않으므로
    PC에서 같은 정보를 TransformStamped로 옮겨 /tf에 실어 준다.
    """

    def __init__(self):
        super().__init__('odom_dynamic_tf')

        self.broadcaster = TransformBroadcaster(self)

        # ESP32 publisher와 QoS를 맞추기 위해 sensor_data(best effort)로 구독
        # - best effort 구독은 reliable publisher도 받을 수 있음
        self.subscription = self.create_subscription(
            Odometry,
            'odom',
            self.odom_callback,
            qos_profile_sensor_data)

        self.get_logger().info('Subscribing: /odom -> broadcasting TF odom -> base_footprint')

    def odom_callback(self, msg: Odometry):
        transform = TransformStamped()

        # 시각과 프레임 이름은 메시지에 적힌 그대로 사용
        transform.header.stamp = msg.header.stamp
        transform.header.frame_id = msg.header.frame_id
        transform.child_frame_id = msg.child_frame_id

        # 위치(x, y, z)
        transform.transform.translation.x = msg.pose.pose.position.x
        transform.transform.translation.y = msg.pose.pose.position.y
        transform.transform.translation.z = msg.pose.pose.position.z

        # 자세(quaternion)
        transform.transform.rotation = msg.pose.pose.orientation

        self.broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = OdomDynamicTf()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl+C 또는 launch 종료 시 정상 종료
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
