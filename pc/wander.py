import math
import random
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def wrap_rad(a):
    return math.atan2(math.sin(a), math.cos(a))


def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


def sector_c(scan, center_deg, half_deg):
    """Các khoảng cách hợp lệ trong dải góc [center-half, center+half] độ (0 = phía trước, + = trái) và tỉ lệ tia hợp lệ."""
    vals, n = [], 0
    for i, r in enumerate(scan.ranges):
        a = math.degrees(scan.angle_min + i * scan.angle_increment)
        if abs(wrap180(a - center_deg)) <= half_deg:
            n += 1
            if math.isfinite(r) and r > 0.05:
                vals.append(r)
    return vals, (len(vals) / n if n else 0.0)


def sector(scan, lo_deg, hi_deg):
    return sector_c(scan, (lo_deg + hi_deg) / 2.0, (hi_deg - lo_deg) / 2.0)


def robust_min(vals, frac, min_frac=0.3):
    """Khoảng cách nhỏ nhất (bỏ 1 tia lẻ nhiễu). Quá ít tia hợp lệ (vật sát LiDAR / mất dữ liệu) -> coi như bị chắn (0)."""
    if frac < min_frac or not vals:
        return 0.0
    s = sorted(vals)
    return s[1] if len(s) >= 5 else s[0]


CELL = 0.4          # m: kích thước ô nhớ vùng đã đi qua

def corridor_clear(scan, bearing_deg, half_width=0.20, max_len=3.0):
    """Quãng đường thoáng (m) dọc hướng bearing_deg, trong hành lang rộng 2*half_width (xe rộng 0.264 m + dư).
    Khe hẹp vẫn được coi là đi qua được nếu bề rộng đủ cho xe."""
    b = math.radians(bearing_deg)
    near, n_near, pts = 0, 0, []
    for i, r in enumerate(scan.ranges):
        d = wrap_rad(scan.angle_min + i * scan.angle_increment - b)
        if abs(d) > math.pi / 2:
            continue
        valid = math.isfinite(r) and r > 0.05
        if abs(d) <= math.radians(15):
            n_near += 1
            near += valid
        if valid and abs(r * math.sin(d)) <= half_width:
            pts.append(r * math.cos(d))
    if n_near == 0 or near / n_near < 0.3 or not pts:
        return 0.0
    pts.sort()
    return min(pts[1] if len(pts) >= 5 else pts[0], max_len)


def bearing_scores(scan, visits=None, pose=None, half=22.0):
    """Điểm cho từng hướng (độ, 0 = trước, + = trái): [(hướng, khoảng thoáng, điểm)].
    Hướng thoáng xa và chưa đi qua -> điểm cao. Hướng có khoảng thoáng < 0.6 m coi như không đi được."""
    out = []
    for b in range(-180, 180, 10):
        clr = corridor_clear(scan, b)
        reach = min(clr, 2.0)
        if visits is None or pose is None:
            score = reach / 2.0 - 0.3 * abs(b) / 180.0
        elif clr < 0.6:
            score = -1e9
        else:
            x, y, yaw = pose
            ang = yaw + math.radians(b)
            nov, n = 0.0, 0
            for d in (0.4, 0.8, 1.2, 1.6):
                if d > reach:
                    break
                cell = (int((x + d * math.cos(ang)) // CELL), int((y + d * math.sin(ang)) // CELL))
                nov += 1.0 / (1.0 + visits.get(cell, 0.0) / 3.0)
                n += 1
            nov = nov / n if n else 0.0
            score = 0.5 * reach / 2.0 + 1.5 * nov - 0.15 * abs(b) / 180.0
        out.append((float(b), clr, score))
    return out


def best_bearing(scan, visits=None, pose=None):
    sc = bearing_scores(scan, visits, pose)
    b, clr, _ = max(sc, key=lambda t: t[2])
    return b, min(clr, 3.0)


class Wander(Node):
    def __init__(self):
        super().__init__('wander')
        for name, val in [('forward_speed', 0.15), ('turn_speed', 0.8), ('stop_dist', 0.40),
                          ('slow_dist', 0.50), ('clear_dist', 0.65), ('side_stop', 0.22),
                          ('front_half', 25.0),             # độ: nửa bề rộng cửa sổ phía trước (xe rộng ~0.27 m)
                          ('pulse_on', 0.4), ('settle', 0.20),  # s: settle = dừng nhìn lại; pulse_on chỉ dùng khi không có /odom
                          ('rot_lead', 14.0),               # độ: dừng quay sớm hơn góc đích chừng này để bù trớn
                          ('random_turn_period', 12.0),     # s: chỉ dùng khi KHÔNG có /odom: cứ ~ chừng này giây lại rẽ ngẫu nhiên (0 = tắt)
                          ('replan_period', 2.0),           # s: kiểm tra xem có hướng mới đáng đi hơn không (có /odom)
                          ('turn_timeout', 25.0), ('backup_speed', 0.10), ('backup_time', 1.5)]:
            self.declare_parameter(name, val)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.pose = None            # (x, y, yaw) trong khung odom
        self.visits = {}            # ô -> số giây đã ở trong ô
        self.next_replan = 0.0
        self.target_yaw = None
        self.rot_deadline = 0.0
        self.scan = None
        self.scan_t = 0.0
        self.state = 'FORWARD'
        self.phase = 'SETTLE'
        self.t_state = self.t_phase = self.turn_start = time.monotonic()
        self.turn_dir = 1
        self.turn_until = 0.0
        self.next_random = self.schedule_random()
        self.create_timer(0.1, self.tick)
        self.get_logger().info('Wander: cho /scan... (Ctrl+C de dung xe)')

    def p(self, name):
        return self.get_parameter(name).value

    def schedule_random(self):
        per = self.p('random_turn_period')
        return time.monotonic() + random.uniform(0.6, 1.4) * per if per > 0 else float('inf')

    def on_scan(self, m):
        self.scan = m
        self.scan_t = time.monotonic()

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)

    def scores(self, s):
        return bearing_scores(s, self.visits if self.pose else None, self.pose)

    def set_state(self, state):
        if state != self.state:
            self.get_logger().info(f'{self.state} -> {state}')
        self.state = state
        self.t_state = time.monotonic()

    def send(self, v, w):
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.pub.publish(t)

    def front_info(self, s):
        half = self.p('front_half')
        front = corridor_clear(s, 0, 0.19)
        flv, flf = sector(s, half, 75)
        frv, frf = sector(s, -75, -half)
        return front, robust_min(flv, flf, 0.15), robust_min(frv, frf, 0.15)

    def back_clear(self, s):
        bv, bf = sector_c(s, 180, 30)
        return robust_min(bv, bf)

    def start_turn(self, now):
        self.set_state('TURN')
        self.phase = 'SETTLE'
        self.t_phase = now
        self.turn_start = now

    # ------------------------------------------------------------------
    def tick(self):
        now = time.monotonic()
        if self.scan is None or now - self.scan_t > 0.6:
            self.send(0.0, 0.0)                         # mất LiDAR -> dừng xe
            return
        s = self.scan
        if self.pose:
            cell = (int(self.pose[0] // CELL), int(self.pose[1] // CELL))
            self.visits[cell] = self.visits.get(cell, 0.0) + 0.1
        if self.state == 'FORWARD':
            self.do_forward(now, s)
        elif self.state == 'RANDOM':
            self.do_random(now, s)
        elif self.state == 'TURN':
            self.do_turn(now, s)
        else:
            self.do_backup(now, s)

    def do_forward(self, now, s):
        front, fl, fr = self.front_info(s)
        side = self.p('side_stop')
        if front < self.p('stop_dist') or fl < side or fr < side:
            self.send(0.0, 0.0)
            self.start_turn(now)
            return
        if self.pose and now >= self.next_replan:       # có /odom: đổi hướng nếu có hướng chưa đi tới đáng giá hơn hẳn
            self.next_replan = now + self.p('replan_period')
            sc = self.scores(s)
            fwd = next(t[2] for t in sc if t[0] == 0.0)
            bb, _, bs = max(sc, key=lambda t: t[2])
            if abs(bb) > 35 and bs > fwd + 0.35:
                self.send(0.0, 0.0)
                self.start_turn(now)
                return
        elif not self.pose and now >= self.next_random:  # không có /odom: rẽ ngẫu nhiên cho đi khắp phòng
            self.turn_dir = random.choice([-1, 1])
            self.turn_until = now + random.uniform(0.6, 1.6)
            self.next_random = self.schedule_random()
            self.set_state('RANDOM')
            return
        self.send(self.p('forward_speed') * (1.0 if front > self.p('slow_dist') else 0.6), 0.0)

    def do_random(self, now, s):
        front, fl, fr = self.front_info(s)
        if front < self.p('stop_dist') or now >= self.turn_until:
            self.send(0.0, 0.0)
            self.start_turn(now) if front < self.p('stop_dist') else self.set_state('FORWARD')
            return
        self.send(0.0, self.turn_dir * self.p('turn_speed'))

    def do_turn(self, now, s):
        if now - self.turn_start > self.p('turn_timeout'):      # quay mãi không thoát
            self.turn_start = now
            self.turn_dir = -self.turn_dir
            if self.back_clear(s) > 0.35:
                self.set_state('BACKUP')
            return
        if self.phase == 'ROT':
            if self.target_yaw is not None and self.pose:
                err = math.degrees(wrap_rad(self.target_yaw - self.pose[2]))   # > 0: còn phải quay trái
                done = err * self.turn_dir <= self.p('rot_lead') or now > self.rot_deadline
            else:
                done = now - self.t_phase >= self.p('pulse_on')
            if done:
                self.phase, self.t_phase = 'SETTLE', now
                self.send(0.0, 0.0)
            else:
                self.send(0.0, self.turn_dir * self.p('turn_speed'))
            return
        # SETTLE: đứng yên, đợi scan mới rồi quyết định
        self.send(0.0, 0.0)
        if now - self.t_phase < self.p('settle') or self.scan_t < self.t_phase + 0.2:
            return
        b, clr = best_bearing(s, self.visits if self.pose else None, self.pose)
        front, fl, fr = self.front_info(s)
        side_ok = fl >= self.p('side_stop') and fr >= self.p('side_stop')
        need = max(self.p('stop_dist') + 0.15, min(self.p('clear_dist'), 0.8 * clr))
        self.get_logger().info(f'TURN: huong tot nhat {b:+.0f} do (thoang {clr:.2f} m), truoc {front:.2f} m',
                               throttle_duration_sec=1.0)
        if abs(b) <= 20 and front >= need and side_ok:
            self.set_state('FORWARD')
            return
        ang = abs(b)
        if abs(b) <= 20:                                # đã gần đúng hướng nhưng chưa an toàn: quay thêm một chút
            self.turn_dir = (-1 if fl < fr else 1) if not side_ok else (1 if b >= 0 else -1)
            ang = 25.0
        elif abs(b) < 150:
            self.turn_dir = 1 if b > 0 else -1
        if self.pose:
            self.target_yaw = wrap_rad(self.pose[2] + math.radians(ang) * self.turn_dir)
            self.rot_deadline = now + ang / 25.0 + 1.5
        else:
            self.target_yaw = None
        self.phase, self.t_phase = 'ROT', now

    def do_backup(self, now, s):
        if now - self.t_state > self.p('backup_time') or self.back_clear(s) < 0.25:
            self.send(0.0, 0.0)
            self.start_turn(now)
            return
        self.send(-self.p('backup_speed'), 0.0)

    def stop(self):
        for _ in range(3):
            self.send(0.0, 0.0)


def main():
    rclpy.init()
    node = Wander()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
