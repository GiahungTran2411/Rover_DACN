import math
import os
import sys

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from std_srvs.srv import Empty
from tf2_ros import TransformBroadcaster

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from odom_math import DeadReckoning


class OpenLoopOdom(Node):
    def __init__(self):
        super().__init__('open_loop_odom')
        self.declare_parameter('linear_scale', 1.0)
        self.declare_parameter('angular_scale', 1.0)
        self.declare_parameter('lag_tau', 0.15)
        self.declare_parameter('rate', 50.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('use_imu', True)
        self.declare_parameter('imu_stale', 0.3)       # s: IMU không có dữ liệu mới quá lâu -> dùng góc từ lệnh
        self.declare_parameter('cmd_stale', 1.0)       # s: không nhận lệnh nào -> coi như xe dừng

        self.dr = DeadReckoning(self.get_parameter('linear_scale').value,
                                self.get_parameter('angular_scale').value,
                                self.get_parameter('lag_tau').value)
        self.v = self.w = 0.0
        self.last_cmd = None
        self.imu_yaw = self.imu_w = None
        self.imu_time = None
        self.imu_warned = False
        self.last_idle_log = 0.0
        self.last = self.get_clock().now()
        self.was_moving = False
        self.last_log = 0.0
        self.br = TransformBroadcaster(self)
        self.pub = self.create_publisher(Odometry, 'odom', 10)
        self.create_subscription(Twist, 'cmd_vel_sent', self.on_cmd, 10)
        self.create_subscription(Imu, 'imu/data', self.on_imu, 50)
        self.create_service(Empty, 'reset_odom', self.on_reset)
        self.create_timer(1.0 / self.get_parameter('rate').value, self.tick)
        self.get_logger().info('Odometry vong ho: tich phan /cmd_vel_sent')

    def on_cmd(self, m: Twist):
        self.v, self.w = m.linear.x, m.angular.z
        self.last_cmd = self.get_clock().now()

    def on_imu(self, m: Imu):
        self.imu_yaw = 2.0 * math.atan2(m.orientation.z, m.orientation.w)
        self.imu_w = m.angular_velocity.z
        self.imu_time = self.get_clock().now()

    def on_reset(self, req, res):
        self.dr.reset()
        self.get_logger().info('Da dat lai odom ve (0, 0, 0)')
        return res

    def tick(self):
        now = self.get_clock().now()
        dt = (now - self.last).nanoseconds * 1e-9
        self.last = now
        if dt <= 0 or dt > 0.5:
            return
        # tham số có thể đổi lúc chạy: ros2 param set /open_loop_odom linear_scale 0.95
        self.dr.linear_scale = self.get_parameter('linear_scale').value
        self.dr.angular_scale = self.get_parameter('angular_scale').value
        self.dr.tau = self.get_parameter('lag_tau').value

        v_cmd, w_cmd = self.v, self.w
        if self.last_cmd is None or (now - self.last_cmd).nanoseconds * 1e-9 > self.get_parameter('cmd_stale').value:
            v_cmd = w_cmd = 0.0
        yaw_meas = w_meas = None
        if self.get_parameter('use_imu').value and self.imu_time is not None \
                and (now - self.imu_time).nanoseconds * 1e-9 < self.get_parameter('imu_stale').value:
            yaw_meas, w_meas = self.imu_yaw, self.imu_w
            self.imu_warned = False
        elif self.get_parameter('use_imu').value and not self.imu_warned:
            self.get_logger().warn('Khong co du lieu IMU -> tam dung goc uoc luong tu lenh (angular_scale)')
            self.imu_warned = True
        v, w = self.dr.step(v_cmd, w_cmd, dt, yaw_meas, w_meas)

        odom_frame = self.get_parameter('odom_frame').value
        base_frame = self.get_parameter('base_frame').value
        qz, qw = math.sin(self.dr.yaw * 0.5), math.cos(self.dr.yaw * 0.5)
        stamp = now.to_msg()

        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = odom_frame
        o.child_frame_id = base_frame
        o.pose.pose.position.x = self.dr.x
        o.pose.pose.position.y = self.dr.y
        o.pose.pose.orientation.z = qz
        o.pose.pose.orientation.w = qw
        o.twist.twist.linear.x = v
        o.twist.twist.angular.z = w
        o.pose.covariance[0] = o.pose.covariance[7] = 0.05
        # xe chạy trên mặt phẳng: z, roll, pitch đều biết chắc (=0) -> sai số nhỏ (1e6 làm RViz vẽ hình khổng lồ)
        o.pose.covariance[14] = o.pose.covariance[21] = o.pose.covariance[28] = 1e-3
        o.pose.covariance[35] = 0.1
        o.twist.covariance[0] = 0.05
        o.twist.covariance[35] = 0.1
        self.pub.publish(o)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = odom_frame
        t.child_frame_id = base_frame
        t.transform.translation.x = self.dr.x
        t.transform.translation.y = self.dr.y
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.br.sendTransform(t)

        # In vị trí khi đang chạy (mỗi 1 s) và 1 lần khi vừa dừng -> dùng để hiệu chỉnh
        moving = abs(v) > 0.01 or abs(w) > 0.01
        tnow = now.nanoseconds * 1e-9
        if not moving and tnow - self.last_idle_log > 10.0:      # khi đứng yên: in mỗi 10 s để kiểm tra trôi góc
            self.get_logger().info(f'(dung yen) x={self.dr.x:.3f} m  y={self.dr.y:.3f} m  yaw={math.degrees(self.dr.yaw):.2f} do')
            self.last_idle_log = tnow
        if (moving and tnow - self.last_log > 1.0) or (self.was_moving and not moving):
            self.get_logger().info(f'x={self.dr.x:.3f} m  y={self.dr.y:.3f} m  yaw={math.degrees(self.dr.yaw):.1f} do')
            self.last_log = tnow
        self.was_moving = moving


def main():
    rclpy.init()
    rclpy.spin(OpenLoopOdom())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
