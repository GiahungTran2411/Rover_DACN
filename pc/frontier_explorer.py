import math
import os
import subprocess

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


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')
        self.declare_parameter('min_frontier_size', 5)      # số ô tối thiểu của 1 cụm frontier
        self.declare_parameter('clearance', 0.20)           # m: đích phải cách vật cản >= giá trị này (footprint ngoài ~0.17 m)
        self.declare_parameter('min_goal_dist', 0.35)       # m: bỏ qua đích quá gần xe
        self.declare_parameter('goal_timeout', 60.0)        # s: quá lâu chưa tới -> hủy, đưa vào danh sách đen
        self.declare_parameter('blacklist_radius', 0.4)     # m
        self.declare_parameter('size_weight', 0.5)          # cụm càng lớn càng được ưu tiên
        self.declare_parameter('done_after', 8)             # số lần liên tiếp không còn frontier -> kết thúc
        self.declare_parameter('save_map_path', '')         # ví dụ /home/user/my_map (rỗng = không lưu)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')

        self.map = None
        self.goal_handle = None
        self.goal_xy = None
        self.goal_t = 0.0
        self.goal_seq = 0
        self.sending = False
        self.cancelling = False
        self.blacklist = []
        self.no_frontier = 0
        self.retries = 0
        self.done = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, qos)
        self.marker_pub = self.create_publisher(Marker, 'explore/goal', 1)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_timer(1.0, self.tick)
        self.get_logger().info('Frontier explorer: cho /map, TF va Nav2 (navigate_to_pose)...')

    # ---------------- dữ liệu vào ----------------
    def on_map(self, m: OccupancyGrid):
        self.map = m

    def robot_xy(self):
        try:
            t = self.tf_buffer.lookup_transform(self.get_parameter('map_frame').value,
                                                self.get_parameter('base_frame').value, rclpy.time.Time())
            return t.transform.translation.x, t.transform.translation.y
        except Exception:
            return None

    # ---------------- tìm frontier ----------------
    def find_frontiers(self):
        m = self.map
        w, h = m.info.width, m.info.height
        data = np.array(m.data, dtype=np.int8).reshape(h, w)
        free = (data >= 0) & (data < 50)
        unk = data == -1
        near_unk = np.zeros_like(unk)
        near_unk[1:, :] |= unk[:-1, :]
        near_unk[:-1, :] |= unk[1:, :]
        near_unk[:, 1:] |= unk[:, :-1]
        near_unk[:, :-1] |= unk[:, 1:]
        cells = set(zip(*np.nonzero(free & near_unk)))
        clusters = []
        while cells:                                         # gom cụm 8 lân cận
            seed = cells.pop()
            stack, cl = [seed], [seed]
            while stack:
                r, c = stack.pop()
                for dr in (-1, 0, 1):
                    for dc in (-1, 0, 1):
                        n = (r + dr, c + dc)
                        if n in cells:
                            cells.remove(n)
                            stack.append(n)
                            cl.append(n)
            clusters.append(cl)
        return data, clusters

    def cell_to_xy(self, r, c):
        i = self.map.info
        return i.origin.position.x + (c + 0.5) * i.resolution, i.origin.position.y + (r + 0.5) * i.resolution

    def has_clearance(self, data, r, c, k):
        h, w = data.shape
        win = data[max(0, r - k):min(h, r + k + 1), max(0, c - k):min(w, c + k + 1)]
        return not np.any(win >= 50)

    def choose_goal(self, data, clusters, rxy):
        res = self.map.info.resolution
        k = max(1, int(self.get_parameter('clearance').value / res))
        min_size = self.get_parameter('min_frontier_size').value
        min_dist = self.get_parameter('min_goal_dist').value
        bl_r = self.get_parameter('blacklist_radius').value
        wgt = self.get_parameter('size_weight').value
        best, best_score = None, None
        stats = {'cum_nho': 0, 'sat_tuong': 0, 'gan_xe': 0, 'trong_danh_sach_den': 0}
        for cl in clusters:
            if len(cl) < min_size:
                stats['cum_nho'] += 1
                continue
            cr = sum(p[0] for p in cl) / len(cl)
            cc = sum(p[1] for p in cl) / len(cl)
            found = False
            for r, c in sorted(cl, key=lambda p: (p[0] - cr) ** 2 + (p[1] - cc) ** 2):   # ô gần tâm cụm nhất, đủ xa tường
                if not self.has_clearance(data, r, c, k):
                    continue
                found = True
                x, y = self.cell_to_xy(r, c)
                d = math.hypot(x - rxy[0], y - rxy[1])
                if d < min_dist:
                    stats['gan_xe'] += 1
                    break
                if any(math.hypot(x - bx, y - by) < bl_r for bx, by in self.blacklist):
                    stats['trong_danh_sach_den'] += 1
                    break
                score = d - wgt * min(len(cl) * res, 2.0)
                if best_score is None or score < best_score:
                    best, best_score = (x, y), score
                break
            if not found:
                stats['sat_tuong'] += 1
        self.last_stats = (len(clusters), stats)
        return best

    # ---------------- vòng lặp chính ----------------
    def tick(self):
        if self.done or self.map is None:
            return
        rxy = self.robot_xy()
        if rxy is None or not self.client.server_is_ready():
            return
        data, clusters = self.find_frontiers()

        if self.goal_xy is not None:                         # đang đi tới 1 đích
            now = self.get_clock().now().nanoseconds * 1e-9
            if self.sending or self.cancelling:
                return
            if now - self.goal_t > self.get_parameter('goal_timeout').value:
                self.get_logger().warn('Qua thoi gian toi dich -> huy, dua vao danh sach den')
                self.blacklist.append(self.goal_xy)
                self.cancel_goal()
                return
            res = self.map.info.resolution
            near = any(math.hypot(*[a - b for a, b in zip(self.cell_to_xy(r, c), self.goal_xy)]) < 3 * res
                       for cl in clusters for r, c in cl)
            if not near:                                     # đích không còn là frontier (đã được quét)
                self.get_logger().info('Dich da duoc quet -> chon dich moi')
                self.cancel_goal()
            return

        goal = self.choose_goal(data, clusters, rxy)
        if goal is None:
            self.no_frontier += 1
            n, st = getattr(self, 'last_stats', (0, {}))
            self.get_logger().info(f'Khong chon duoc dich ({self.no_frontier}/{self.get_parameter("done_after").value}): '
                                   f'{n} cum frontier, loai vi {st}, danh sach den={len(self.blacklist)}',
                                   throttle_duration_sec=2.0)
            if self.no_frontier >= self.get_parameter('done_after').value:
                if self.blacklist and self.retries < 2:      # cho cơ hội thứ hai: các đích bị loại có thể do xe bị kẹt
                    self.retries += 1
                    self.get_logger().info(f'Xoa danh sach den ({len(self.blacklist)} diem), thu lai lan {self.retries}/2')
                    self.blacklist = []
                    self.no_frontier = 0
                else:
                    self.finish()
            return
        self.no_frontier = 0
        self.send_goal(goal, rxy)

    # ---------------- gửi / hủy đích ----------------
    def send_goal(self, goal, rxy):
        self.goal_seq += 1
        seq = self.goal_seq
        msg = NavigateToPose.Goal()
        msg.pose = PoseStamped()
        msg.pose.header.frame_id = self.get_parameter('map_frame').value
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = goal
        yaw = math.atan2(goal[1] - rxy[1], goal[0] - rxy[0])
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        self.goal_xy = goal
        self.goal_t = self.get_clock().now().nanoseconds * 1e-9
        self.sending = True
        self.cancelling = False
        self.publish_marker(goal)
        self.get_logger().info(f'Dich moi: x={goal[0]:.2f} y={goal[1]:.2f}')
        fut = self.client.send_goal_async(msg)
        fut.add_done_callback(lambda f: self.on_goal_response(f, seq))

    def on_goal_response(self, fut, seq):
        if seq != self.goal_seq:
            return
        self.sending = False
        gh = fut.result()
        if not gh.accepted:
            self.get_logger().warn('Nav2 tu choi dich -> dua vao danh sach den')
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
            self.get_logger().warn(f'Khong toi duoc dich (status={status}) -> dua vao danh sach den')
            self.blacklist.append(self.goal_xy)
        self.goal_xy = None
        self.goal_handle = None
        self.cancelling = False
        self.clear_marker()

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

    def clear_marker(self):
        mk = Marker()
        mk.header.frame_id = self.get_parameter('map_frame').value
        mk.ns, mk.id, mk.action = 'explore', 0, Marker.DELETE
        self.marker_pub.publish(mk)

    def finish(self):
        self.done = True
        self.clear_marker()
        self.get_logger().info('HET FRONTIER: da quet xong vung co the toi duoc.')
        path = self.get_parameter('save_map_path').value
        if path:
            path = os.path.abspath(os.path.expanduser(path))      # map_saver không tự đổi dấu ~
            try:
                os.makedirs(os.path.dirname(path), exist_ok=True)
            except OSError as e:
                self.get_logger().error(f'Khong tao duoc thu muc luu ban do: {e}')
                return
            self.get_logger().info(f'Luu ban do -> {path}.yaml / {path}.pgm')
            subprocess.Popen(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', path])


def main():
    rclpy.init()
    rclpy.spin(FrontierExplorer())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
