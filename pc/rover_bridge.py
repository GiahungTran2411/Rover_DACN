import math, socket, struct
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu


class RoverBridge(Node):
    def __init__(self):
        super().__init__('rover_bridge')
        self.declare_parameter('scan_port', 9000)
        self.declare_parameter('cmd_port', 9001)
        self.declare_parameter('frame_id', 'laser_link')
        self.declare_parameter('range_min', 0.12)
        self.declare_parameter('range_max', 8.0)
        self.declare_parameter('max_linear', 0.30)
        self.declare_parameter('max_angular', 1.5)
        self.declare_parameter('min_linear', 0.1)   # m/s: lệnh tiến/lùi nhỏ hơn mức này mà xe không nhúc nhích -> nâng lên mức này
        self.declare_parameter('min_angular', 0.9)   # rad/s: như trên cho quay (xe 4 bánh trượt cần lực lớn hơn để quay)
        self.declare_parameter('cmd_timeout', 0.7)   # s: quá lâu không có /cmd_vel -> gửi lệnh dừng

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('0.0.0.0', self.get_parameter('scan_port').value))
        self.sock.setblocking(False)
        self.esp_ip = None
        self.cmd_seq = 0
        self.v = self.w = 0.0
        self.cmd_time = None
        self.count = 0

        self.pub = self.create_publisher(LaserScan, 'scan', 10)
        self.pub_imu = self.create_publisher(Imu, 'imu/data', 10)           # yaw + gyro + accel từ MPU6050
        self.pub_sent = self.create_publisher(Twist, 'cmd_vel_sent', 10)   # lệnh THỰC SỰ gửi cho xe (dùng tính odometry)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_timer(0.005, self.poll)
        self.create_timer(0.05, self.send_cmd)
        self.create_timer(2.0, self.report)
        self.get_logger().info('Dang cho ESP32... (publish /scan, nhan /cmd_vel)')

    # ---------- /cmd_vel -> UDP ----------
    def on_cmd(self, m: Twist):
        ml = self.get_parameter('max_linear').value
        ma = self.get_parameter('max_angular').value
        v = max(-ml, min(ml, m.linear.x))
        w = max(-ma, min(ma, m.angular.z))
        # vượt vùng chết của động cơ: lệnh quá nhỏ (nhưng khác 0) -> nâng lên mức tối thiểu xe thực sự chạy được
        mv = self.get_parameter('min_linear').value
        mw = self.get_parameter('min_angular').value
        if 0.01 < abs(v) < mv:
            v = math.copysign(mv, v)
        elif abs(v) <= 0.01:
            v = 0.0
        if 0.05 < abs(w) < mw:
            w = math.copysign(mw, w)
        elif abs(w) <= 0.05:
            w = 0.0
        self.v, self.w = v, w
        self.cmd_time = self.get_clock().now()

    def send_cmd(self):
        if self.esp_ip is None:
            return
        v, w = self.v, self.w
        if self.cmd_time is None or (self.get_clock().now() - self.cmd_time).nanoseconds * 1e-9 > self.get_parameter('cmd_timeout').value:
            v = w = 0.0
        sent = Twist(); sent.linear.x = float(v); sent.angular.z = float(w)
        self.pub_sent.publish(sent)
        self.cmd_seq = (self.cmd_seq + 1) & 0xFFFF
        try:
            self.sock.sendto(struct.pack('<HHff', 0xC3D4, self.cmd_seq, v, w),
                             (self.esp_ip, self.get_parameter('cmd_port').value))
        except OSError as e:
            self.get_logger().warn(f'Gui lenh loi: {e}')

    # ---------- UDP -> /scan ----------
    def poll(self):
        for _ in range(10):
            try:
                data, addr = self.sock.recvfrom(4096)
            except BlockingIOError:
                return
            if len(data) < 8:
                continue
            magic0 = struct.unpack_from('<H', data, 0)[0]
            if magic0 == 0x1B1B and len(data) >= 32:             # gói IMU
                if self.esp_ip != addr[0]:
                    self.esp_ip = addr[0]
                    self.get_logger().info(f'Tim thay ESP32 tai {self.esp_ip}')
                yaw, gx, gy, gz, ax, ay, az = struct.unpack_from('<7f', data, 4)
                m = Imu()
                m.header.stamp = self.get_clock().now().to_msg()
                m.header.frame_id = 'base_link'
                m.orientation.z = math.sin(yaw * 0.5)
                m.orientation.w = math.cos(yaw * 0.5)
                m.orientation_covariance[0] = m.orientation_covariance[4] = 0.05
                m.orientation_covariance[8] = 0.01
                m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gx, gy, gz
                m.angular_velocity_covariance[0] = m.angular_velocity_covariance[4] = m.angular_velocity_covariance[8] = 0.01
                m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = ax, ay, az
                m.linear_acceleration_covariance[0] = m.linear_acceleration_covariance[4] = m.linear_acceleration_covariance[8] = 0.1
                self.pub_imu.publish(m)
                continue
            magic, seq, scan_ms, bins = struct.unpack_from('<HHHH', data, 0)
            if magic != 0xA55A or bins == 0 or len(data) < 8 + 2 * bins:
                continue
            if self.esp_ip != addr[0]:
                self.esp_ip = addr[0]
                self.get_logger().info(f'Tim thay ESP32 tai {self.esp_ip}')
            mm = struct.unpack_from(f'<{bins}H', data, 8)
            m = LaserScan()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = self.get_parameter('frame_id').value
            m.angle_min = 0.0
            m.angle_increment = 2.0 * math.pi / bins
            m.angle_max = m.angle_increment * (bins - 1)
            m.scan_time = scan_ms / 1000.0
            m.time_increment = m.scan_time / bins
            m.range_min = float(self.get_parameter('range_min').value)
            m.range_max = float(self.get_parameter('range_max').value)
            m.ranges = [v / 1000.0 if v > 0 else float('inf') for v in mm]
            self.pub.publish(m)
            self.count += 1

    def report(self):
        self.get_logger().info(f'{self.count / 2.0:.1f} scan/s | cmd v={self.v:.2f} w={self.w:.2f}')
        self.count = 0


def main():
    rclpy.init()
    rclpy.spin(RoverBridge())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
