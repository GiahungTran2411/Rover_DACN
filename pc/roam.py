import math
import random
from collections import deque

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker

VCELL = 0.4        # m: ô nhớ vùng đã đi qua


def inflate(mask, k):
    """Giãn vùng True ra k ô (hình tròn)."""
    h, w = mask.shape
    pad = np.pad(mask, k)
    out = np.zeros_like(mask)
    for dr in range(-k, k + 1):
        for dc in range(-k, k + 1):
            if dr * dr + dc * dc <= k * k:
                out |= pad[k + dr:k + dr + h, k + dc:k + dc + w]
    return out


def reachable_cells(trav, start):
    """BFS 8 lân cận trên lưới đi được, trả về ma trận bool các ô tới được từ start (r, c)."""
    h, w = trav.shape
    seen = np.zeros_like(trav)
    if not trav[start]:
        best = None                                   # xe đang sát tường: lấy ô đi được gần nhất
        for rad in range(1, 9):
            for dr in range(-rad, rad + 1):
                for dc in range(-rad, rad + 1):
                    r, c = start[0] + dr, start[1] + dc
                    if 0 <= r < h and 0 <= c < w and trav[r, c]:
                        best = (r, c)
                        break
                if best:
                    break
            if best:
                break
        if best is None:
            return seen
        start = best
    seen[start] = True
    dq = deque([start])
    while dq:
        r, c = dq.popleft()
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                rr, cc = r + dr, c + dc
                if 0 <= rr < h and 0 <= cc < w and trav[rr, cc] and not seen[rr, cc]:
                    seen[rr, cc] = True
                    dq.append((rr, cc))
    return seen


def pick_goal(data, res, origin, robot_xy, visits, blacklist, clearance=0.22,
              min_goal=0.8, max_goal=6.0, bl_radius=0.5, rng=random):
    """Chọn điểm đến: tới được + đủ xa tường + ít đi qua. Trả về ((x, y), độ_mới) hoặc None."""
    h, w = data.shape
    occ = data >= 50
    free = (data >= 0) & (data < 50)
    k = max(1, int(round(clearance / res)))
    trav = free & ~inflate(occ, k)
    rc = (int((robot_xy[1] - origin[1]) / res), int((robot_xy[0] - origin[0]) / res))
    if not (0 <= rc[0] < h and 0 <= rc[1] < w):
        return None
    reach = reachable_cells(trav, rc)
    best, best_score, best_nov = None, -1e9, 0.0
    for r in range(0, h, 3):
        for c in range(0, w, 3):
            if not reach[r, c]:
                continue
            x, y = origin[0] + (c + 0.5) * res, origin[1] + (r + 0.5) * res
            d = math.hypot(x - robot_xy[0], y - robot_xy[1])
            if d < min_goal or d > max_goal:
                continue
            if any(math.hypot(x - bx, y - by) < bl_radius for bx, by in blacklist):
                continue
            ix, iy = int(x // VCELL), int(y // VCELL)
            tot = sum(visits.get((ix + i, iy + j), 0.0) for i in (-1, 0, 1) for j in (-1, 0, 1))
            nov = 1.0 / (1.0 + tot / 3.0)
            score = 2.0 * nov - 0.15 * d + rng.random() * 0.1
            if score > best_score:
                best, best_score, best_nov = (x, y), score, nov
    return (best, best_nov) if best else None


class Roam(Node):
    def __init__(self):
        super().__init__('roam')
        self.declare_parameter('clearance', 0.22)       # m: điểm đến cách tường ít nhất chừng này
        self.declare_parameter('min_goal', 0.8)         # m
        self.declare_parameter('max_goal', 6.0)         # m
        self.declare_parameter('goal_timeout', 90.0)    # s
        self.declare_parameter('blacklist_radius', 0.5)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.map = None
        self.visits = {}
        self.blacklist = []
        self.goal_handle = None
        self.goal_xy = None
        self.goal_t = 0.0
        self.goal_seq = 0
        self.sending = False
        self.cancelling = False
        self.n_goals = 0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, 'map', lambda m: setattr(self, 'map', m), qos)
        self.marker_pub = self.create_publisher(Marker, 'explore/goal', 1)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_timer(1.0, self.tick)
        self.get_logger().info('Roam: cho /map, TF va Nav2...')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def robot_xy(self):
        try:
            t = self.tf_buffer.lookup_transform(self.get_parameter('map_frame').value,
                                                self.get_parameter('base_frame').value, rclpy.time.Time())
            return t.transform.translation.x, t.transform.translation.y
        except Exception:
            return None

    def tick(self):
        if self.map is None or not self.client.server_is_ready():
            return
        rxy = self.robot_xy()
        if rxy is None:
            return
        key = (int(rxy[0] // VCELL), int(rxy[1] // VCELL))
        self.visits[key] = self.visits.get(key, 0.0) + 1.0
        if self.goal_xy is not None:
            if not (self.sending or self.cancelling) and self.now() - self.goal_t > self.get_parameter('goal_timeout').value:
                self.get_logger().warn('Qua thoi gian toi dich -> huy, chon diem khac')
                self.blacklist.append(self.goal_xy)
                self.cancel_goal()
            return
        m = self.map
        data = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
        res = m.info.resolution
        origin = (m.info.origin.position.x, m.info.origin.position.y)
        got = pick_goal(data, res, origin, rxy, self.visits, self.blacklist,
                        self.get_parameter('clearance').value, self.get_parameter('min_goal').value,
                        self.get_parameter('max_goal').value, self.get_parameter('blacklist_radius').value)
        if got is None:
            self.get_logger().info('Khong co diem nao toi duoc (xe sat tuong? ban do chua du?) -> doi...',
                                   throttle_duration_sec=5.0)
            if self.blacklist:
                self.blacklist = []
            return
        self.send_goal(got[0], rxy, got[1])

    def send_goal(self, goal, rxy, nov):
        self.goal_seq += 1
        seq = self.goal_seq
        self.n_goals += 1
        if self.n_goals % 8 == 0:
            self.blacklist = []                          # cho các điểm từng lỗi cơ hội mới
        msg = NavigateToPose.Goal()
        msg.pose = PoseStamped()
        msg.pose.header.frame_id = self.get_parameter('map_frame').value
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = goal
        yaw = math.atan2(goal[1] - rxy[1], goal[0] - rxy[0])
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        self.goal_xy, self.goal_t = goal, self.now()
        self.sending, self.cancelling = True, False
        self.publish_marker(goal)
        self.get_logger().info(f'Diem moi #{self.n_goals}: x={goal[0]:.2f} y={goal[1]:.2f} (do moi {nov:.2f})')
        self.client.send_goal_async(msg).add_done_callback(lambda f: self.on_response(f, seq))

    def on_response(self, fut, seq):
        if seq != self.goal_seq:
            return
        self.sending = False
        gh = fut.result()
        if not gh.accepted:
            self.get_logger().warn('Nav2 tu choi diem -> chon diem khac')
            self.blacklist.append(self.goal_xy)
            self.goal_xy = None
            return
        self.goal_handle = gh
        gh.get_result_async().add_done_callback(lambda f: self.on_result(f, seq))

    def on_result(self, fut, seq):
        if seq != self.goal_seq:
            return
        status = fut.result().status
        if status != GoalStatus.STATUS_SUCCEEDED and not self.cancelling and self.goal_xy is not None:
            self.get_logger().warn(f'Khong toi duoc diem (status={status}) -> chon diem khac')
            self.blacklist.append(self.goal_xy)
        self.goal_xy, self.goal_handle, self.cancelling = None, None, False

    def cancel_goal(self):
        if self.goal_handle is None:
            self.goal_xy = None
            return
        self.cancelling = True
        self.goal_handle.cancel_goal_async()

    def publish_marker(self, goal):
        mk = Marker()
        mk.header.frame_id = self.get_parameter('map_frame').value
        mk.ns, mk.id, mk.type, mk.action = 'explore', 0, Marker.SPHERE, Marker.ADD
        mk.pose.position.x, mk.pose.position.y = goal
        mk.pose.orientation.w = 1.0
        mk.scale.x = mk.scale.y = mk.scale.z = 0.15
        mk.color.r, mk.color.g, mk.color.b, mk.color.a = 1.0, 0.4, 0.0, 1.0
        self.marker_pub.publish(mk)


def main():
    rclpy.init()
    rclpy.spin(Roam())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
