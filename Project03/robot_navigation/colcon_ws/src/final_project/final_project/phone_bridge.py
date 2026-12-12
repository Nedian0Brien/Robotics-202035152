import base64
import json
import math
import socket
import struct
import threading
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan

PORT = 9100
NAV_STATES = {
    GoalStatus.STATUS_SUCCEEDED: 'succeeded',
    GoalStatus.STATUS_ABORTED: 'aborted',
    GoalStatus.STATUS_CANCELED: 'canceled',
}
MIN_FRONTIER = 0.3      # m, 이보다 짧은 경계는 잡음으로 보고 무시함
BLOCK_RADIUS = 0.5      # m, 가지 못한 지점 주변의 경계는 다시 고르지 않음
MAP_WAIT = 6.0          # s, 도착 뒤 새 지도를 기다리는 최대 시간


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def find_frontiers(msg):
    """빈 칸과 미탐색 칸의 경계를 묶은 덩어리 목록(셀 좌표)"""
    w, h = msg.info.width, msg.info.height
    grid = np.array(msg.data, dtype=np.int8).reshape(h, w)
    free = (grid >= 0) & (grid < 25)
    # 레이저 빔 사이에 한 줄로 남은 미탐색 칸은 경계로 보지 않음. 주변 9칸 중 5칸 이상이 미탐색일 때만 셈
    raw = np.pad(grid == -1, 1).astype(np.int8)
    around = sum(raw[1 + dr:h + 1 + dr, 1 + dc:w + 1 + dc] for dr in (-1, 0, 1) for dc in (-1, 0, 1))
    unknown = (grid == -1) & (around >= 5)
    near_unknown = np.zeros_like(unknown)
    near_unknown[1:, :] |= unknown[:-1, :]
    near_unknown[:-1, :] |= unknown[1:, :]
    near_unknown[:, 1:] |= unknown[:, :-1]
    near_unknown[:, :-1] |= unknown[:, 1:]
    edge = free & near_unknown

    # 8방향으로 이어진 경계 칸을 한 덩어리로 묶음
    seen = np.zeros_like(edge)
    clusters = []
    for r0, c0 in zip(*np.nonzero(edge)):
        if seen[r0, c0]:
            continue
        seen[r0, c0] = True
        cells, queue = [], deque([(r0, c0)])
        while queue:
            r, c = queue.popleft()
            cells.append((r, c))
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    rr, cc = r + dr, c + dc
                    if 0 <= rr < h and 0 <= cc < w and edge[rr, cc] and not seen[rr, cc]:
                        seen[rr, cc] = True
                        queue.append((rr, cc))
        clusters.append(cells)
    return clusters


class PhoneBridge(Node):
    """지도·스캔·자세를 폰에 보내고 폰의 목표를 Nav2에 넘기는 노드"""

    def __init__(self):
        super().__init__('phone_bridge')
        self.phones = []
        self.lock = threading.Lock()
        self.send_lock = threading.Lock()
        self.map_msg = None
        self.map_stamp = 0.0
        self.goal_handle = None
        self.goal_pending = False
        self.cancel_pending = False
        self.last_feedback = 0.0

        # 주행: 폰 목표를 기다리며 멈춰 있음. 탐색: 지도 경계로 스스로 이동함
        self.mode = 'drive'
        self.slam = False
        self.blocked = []
        self.explore_goal = None
        self.explore_wait = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # map_server·slam_toolbox 모두 마지막 지도를 남겨 두는 QoS로 발행함
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, map_qos)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Path, 'plan', self.on_plan, 10)
        self.create_timer(0.1, self.send_pose)
        self.create_timer(1.0, self.explore_step)

        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind(('0.0.0.0', PORT))
        self.server.listen()
        threading.Thread(target=self.accept_loop, daemon=True).start()
        self.get_logger().info(f'폰 연결 대기: TCP {PORT}')

    # ---------- 폰 연결 ----------

    def accept_loop(self):
        while True:
            try:
                conn, addr = self.server.accept()
            except OSError:
                # 종료할 때 서버 소켓을 닫으면 여기서 빠져나옴
                return
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            # 폰이 화면 잠김 등으로 읽기를 멈추면 1초 뒤 전송 실패로 끊어 ROS 콜백이 멈추지 않게 함
            conn.setsockopt(socket.SOL_SOCKET, socket.SO_SNDTIMEO, struct.pack('ll', 1, 0))
            self.get_logger().info(f'폰 연결: {addr[0]}')
            with self.lock:
                self.phones.append(conn)
            self.send_to(conn, self.mode_json())
            if self.map_msg is not None:
                self.send_to(conn, self.map_json(self.map_msg))
            threading.Thread(target=self.read_loop, args=(conn,), daemon=True).start()

    def read_loop(self, conn):
        # 한 줄에 JSON 하나씩 받음. 폰이 꺼지거나 Wi-Fi가 끊기면 연결을 정리함
        try:
            for line in conn.makefile('r', encoding='utf-8'):
                msg = json.loads(line)
                if msg['type'] == 'goal':
                    # 탐색 중에 지도를 누르면 주행 모드로 바꾸고 그 지점으로 감
                    self.set_mode('drive', cancel=False)
                    self.send_goal(msg['x'], msg['y'], msg['yaw'])
                elif msg['type'] == 'cancel':
                    self.cancel_goal()
                elif msg['type'] == 'mode':
                    self.set_mode(msg['mode'])
        except (OSError, ValueError):
            # 연결이 끊기거나 종료 중 소켓이 닫힘(ValueError는 깨진 JSON 줄 포함)
            pass
        self.drop(conn)

    def send_to(self, conn, data):
        # 접속 직후 지도 전송과 ROS 콜백 전송이 한 줄 안에서 섞이지 않게 함
        try:
            with self.send_lock:
                conn.sendall(data)
        except OSError:
            self.drop(conn)

    def broadcast(self, msg):
        data = (json.dumps(msg, separators=(',', ':')) + '\n').encode()
        with self.lock:
            clients = list(self.phones)
        for conn in clients:
            self.send_to(conn, data)

    def drop(self, conn):
        with self.lock:
            if conn in self.phones:
                self.phones.remove(conn)
                self.get_logger().info('폰 연결 끊김')
            last = not self.phones
        conn.close()
        # 핫스팟이 끊겨 아무도 보고 있지 않으면 스스로 돌아다니지 않게 탐색을 멈춤
        if last and self.mode == 'explore':
            self.set_mode('drive')

    # ---------- 주행·탐색 모드 ----------

    def mode_json(self, note=None):
        data = {'type': 'mode', 'mode': self.mode, 'slam': self.slam}
        if note:
            data['note'] = note
        return (json.dumps(data, separators=(',', ':')) + '\n').encode()

    def broadcast_mode(self, note=None):
        data = self.mode_json(note)
        with self.lock:
            clients = list(self.phones)
        for conn in clients:
            self.send_to(conn, data)

    def set_mode(self, mode, cancel=True, note=None):
        if mode == 'explore' and not self.slam:
            # 저장된 지도(AMCL)에는 새로 채울 경계가 없음
            self.broadcast_mode('no_slam')
            return
        changed = mode != self.mode
        self.mode = mode
        self.blocked = []
        self.explore_goal = None
        self.explore_wait = None
        if changed and cancel:
            self.cancel_goal()
        self.get_logger().info(f'모드: {mode}')
        self.broadcast_mode(note)

    def explore_step(self):
        # slam_toolbox가 떠 있을 때만 탐색할 수 있음
        slam = 'slam_toolbox' in self.get_node_names()
        if slam != self.slam:
            self.slam = slam
            if not slam and self.mode == 'explore':
                self.set_mode('drive')
            else:
                self.broadcast_mode()
        if self.mode != 'explore' or self.goal_handle is not None or self.goal_pending or self.map_msg is None:
            return
        # 도착 뒤에는 새 지도가 올 때까지 기다렸다가 다음 경계를 고름
        if self.explore_wait is not None:
            stamp, since = self.explore_wait
            if self.map_stamp == stamp and time.monotonic() - since < MAP_WAIT:
                return
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except Exception as e:
            # 위치를 아직 모르면 다음 주기에 다시 시도함
            self.get_logger().warn(f'탐색 대기: 로봇 위치 없음 ({e})', throttle_duration_sec=5.0)
            return
        target = self.pick_frontier(tf.transform.translation.x, tf.transform.translation.y)
        if target is None:
            self.get_logger().info('탐색 완료: 남은 경계 없음')
            self.set_mode('drive', note='explored')
            return
        self.explore_goal = target
        self.explore_wait = None
        x, y, yaw = target
        # 탐색이 고른 목표도 폰 화면에 표시함
        self.broadcast({'type': 'goal', 'x': round(x, 2), 'y': round(y, 2)})
        self.send_goal(x, y, yaw)

    def pick_frontier(self, rx, ry):
        info = self.map_msg.info
        res, ox, oy = info.resolution, info.origin.position.x, info.origin.position.y
        best = None
        clusters = find_frontiers(self.map_msg)
        for cells in clusters:
            if len(cells) * res < MIN_FRONTIER:
                continue
            # 덩어리 무게중심에 가장 가까운 경계 칸을 목표로 삼음
            rows, cols = np.array(cells).T
            i = np.argmin((rows - rows.mean()) ** 2 + (cols - cols.mean()) ** 2)
            x = ox + (cols[i] + 0.5) * res
            y = oy + (rows[i] + 0.5) * res
            if any(math.hypot(x - bx, y - by) < BLOCK_RADIUS for bx, by in self.blocked):
                continue
            d = math.hypot(x - rx, y - ry)
            if d < 0.3:
                continue
            # 가까울수록, 경계가 길수록 먼저 감
            score = d - 0.5 * len(cells) * res
            if best is None or score < best[0]:
                best = (score, x, y, math.atan2(y - ry, x - rx))
        if best is None:
            self.get_logger().info(f'경계 {len(clusters)}개 중 갈 곳 없음 (제외 {len(self.blocked)}곳)')
            return None
        return best[1:]

    # ---------- ROS → 폰 ----------

    def map_json(self, msg):
        info = msg.info
        # 미탐색(-1)은 255로 바꿔 바이트 하나에 담음
        cells = bytes(v & 0xFF for v in msg.data)
        data = {
            'type': 'map', 'res': info.resolution, 'w': info.width, 'h': info.height,
            'ox': info.origin.position.x, 'oy': info.origin.position.y,
            'data': base64.b64encode(cells).decode(),
        }
        return (json.dumps(data, separators=(',', ':')) + '\n').encode()

    def on_map(self, msg):
        self.map_msg = msg
        self.map_stamp = time.monotonic()
        data = self.map_json(msg)
        with self.lock:
            clients = list(self.phones)
        for conn in clients:
            self.send_to(conn, data)

    def on_scan(self, msg):
        if not self.phones:
            return
        try:
            tf = self.tf_buffer.lookup_transform('map', msg.header.frame_id, Time())
        except Exception:
            return
        tx, ty = tf.transform.translation.x, tf.transform.translation.y
        th = yaw_of(tf.transform.rotation)
        pts = []
        for i, r in enumerate(msg.ranges):
            if not msg.range_min < r < msg.range_max:
                continue
            a = th + msg.angle_min + i * msg.angle_increment
            # cm 단위로 반올림해 전송량을 줄임
            pts += [round(tx + r * math.cos(a), 2), round(ty + r * math.sin(a), 2)]
        self.broadcast({'type': 'scan', 'pts': pts})

    def on_plan(self, msg):
        # 경로점이 촘촘해 5개마다 1개만 보냄
        poses = msg.poses[::5] + msg.poses[-1:]
        pts = []
        for p in poses:
            pts += [round(p.pose.position.x, 2), round(p.pose.position.y, 2)]
        self.broadcast({'type': 'plan', 'pts': pts})

    def send_pose(self):
        if not self.phones:
            return
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except Exception:
            return
        t = tf.transform
        self.broadcast({'type': 'pose', 'x': round(t.translation.x, 3),
                        'y': round(t.translation.y, 3), 'yaw': round(yaw_of(t.rotation), 3)})

    # ---------- 폰 → Nav2 ----------

    def send_goal(self, x, y, yaw):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        if not self.nav.server_is_ready():
            self.broadcast({'type': 'nav', 'state': 'unavailable'})
            if self.mode == 'explore':
                self.set_mode('drive')
            return
        self.get_logger().info(f'목표 수신: ({x:.2f}, {y:.2f})')
        # 이전 목표가 새 목표에 밀려 끝난 결과는 화면에 보내지 않음
        self.goal_handle = None
        self.goal_pending = True
        self.cancel_pending = False
        future = self.nav.send_goal_async(goal, feedback_callback=self.on_feedback)
        future.add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        handle = future.result()
        self.goal_pending = False
        if not handle.accepted:
            if self.explore_goal is not None:
                self.blocked.append(self.explore_goal[:2])
                self.explore_goal = None
            self.broadcast({'type': 'nav', 'state': 'rejected'})
            return
        self.goal_handle = handle
        self.broadcast({'type': 'nav', 'state': 'active'})
        handle.get_result_async().add_done_callback(
            lambda f: self.on_result(handle, f.result().status))
        # 수락 전에 정지를 눌렀으면 바로 취소함
        if self.cancel_pending:
            self.cancel_goal()

    def on_feedback(self, msg):
        # 피드백이 수십 Hz로 와서 0.2초 간격으로만 보냄
        now = time.monotonic()
        if now - self.last_feedback < 0.2:
            return
        self.last_feedback = now
        self.broadcast({'type': 'nav', 'state': 'active',
                        'dist': round(msg.feedback.distance_remaining, 2)})

    def on_result(self, handle, status):
        # 새 목표로 대체된 이전 목표의 결과는 무시함
        if handle is not self.goal_handle:
            return
        self.goal_handle = None
        state = NAV_STATES.get(status, 'idle')
        if self.mode == 'explore' and self.explore_goal is not None:
            # 가지 못한 경계는 제외하고, 다음 경계는 새 지도를 받은 뒤 고름
            if state == 'aborted':
                self.blocked.append(self.explore_goal[:2])
            self.explore_goal = None
            self.explore_wait = (self.map_stamp, time.monotonic())
        self.broadcast({'type': 'nav', 'state': state})

    def cancel_goal(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        elif self.goal_pending:
            self.cancel_pending = True


def main():
    rclpy.init()
    node = PhoneBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # 폰 연결과 대기 소켓을 먼저 닫아 스레드가 종료 중인 노드를 건드리지 않게 함
        with node.lock:
            phones = list(node.phones)
            node.phones.clear()
        for conn in phones:
            try:
                conn.close()
            except OSError:
                pass
        node.server.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
