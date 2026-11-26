import math


def wrap_pi(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


class DeadReckoning:
    def __init__(self, linear_scale=1.0, angular_scale=1.0, tau=0.15):
        self.linear_scale = linear_scale      # tốc độ thực / tốc độ lệnh
        self.angular_scale = angular_scale    # (chỉ dùng khi KHÔNG có IMU)
        self.tau = tau                        # độ trễ của xe (s)
        self.x = self.y = self.yaw = 0.0
        self.vf = self.wf = 0.0
        self.yaw_offset = None                # yaw_IMU - yaw_odom (căn gốc theo lần đo đầu tiên)

    def reset(self):
        self.x = self.y = self.yaw = 0.0
        self.yaw_offset = None                # lần đo IMU kế tiếp sẽ định nghĩa lại gốc

    def step(self, v_cmd, w_cmd, dt, yaw_meas=None, w_meas=None):
        a = dt / (self.tau + dt)
        self.vf += a * (v_cmd - self.vf)
        self.wf += a * (w_cmd - self.wf)
        v = self.vf * self.linear_scale
        if yaw_meas is not None:
            if self.yaw_offset is None:
                self.yaw_offset = wrap_pi(yaw_meas - self.yaw)
            new_yaw = wrap_pi(yaw_meas - self.yaw_offset)
            dyaw = wrap_pi(new_yaw - self.yaw)
            w = w_meas if w_meas is not None else dyaw / dt
        else:
            self.yaw_offset = None            # mất IMU: lần sau căn lại để không bị nhảy góc
            w = self.wf * self.angular_scale
            dyaw = w * dt
            new_yaw = wrap_pi(self.yaw + dyaw)
        yaw_mid = self.yaw + 0.5 * dyaw
        self.x += v * math.cos(yaw_mid) * dt
        self.y += v * math.sin(yaw_mid) * dt
        self.yaw = new_yaw
        return v, w
