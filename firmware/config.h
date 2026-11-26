#pragma once
#include <Arduino.h>

// Điều chỉnh WIFI_SSID (tên Wifi), WIFI_PASS (mật khẩu Wifi) và PC_IP (IP máy tính cá nhân)
#define WIFI_SSID   "thao ngan"
#define WIFI_PASS   "ngan6869@"
#define PC_IP       "192.168.1.254"     // IP laptop (hostname -I)
#define SCAN_PORT   9000                // ESP32 -> PC : dữ liệu LiDAR
#define CMD_PORT    9001                // PC -> ESP32 : lệnh điều khiển

// Chân LiDAR
#define PIN_LIDAR_RX  14                // nối với Tx của YDLIDAR X2

// Chân động cơ
enum WheelId { LF = 0, LR = 1, RF = 2, RR = 3 };   // Trái-trước, Trái-sau, Phải-trước, Phải-sau
struct MotorPins { uint8_t pwm, in1, in2; };
static const MotorPins MOTOR_PINS[4] = {
  {4, 5, 6},      // LF : TB6612 #1 kênh A (PWMA, AIN1, AIN2)
  {7, 15, 16},    // LR : TB6612 #1 kênh B (PWMB, BIN1, BIN2)
  {17, 18, 8},    // RF : TB6612 #2 kênh A
  {9, 10, 11}     // RR : TB6612 #2 kênh B
};
// Đặt true cho bánh nào quay NGƯỢC khi xe tiến
static const bool MOTOR_INVERT[4] = {false, false, true, true};   // kết quả test: 2 bánh phải cần đảo

// Hệ số bù tốc độ từng bánh (LF, LR, RF, RR): bù cho các motor khỏe/yếu khác nhau.
// Chỉnh bằng lệnh 'g' trong Serial Monitor rồi ghi số tốt nhất vào đây.
static const float MOTOR_GAIN_INIT[4] = {1.00f, 1.00f, 1.00f, 1.00f};

// IMU MPU6050
#define IMU_YAW_SIGN  1.0f              // +1: quay TRÁI (ngược chiều kim đồng hồ) thì yaw tăng. Đổi -1 nếu ngược.
#define IMU_SEND_MS   20                // gửi dữ liệu IMU về PC mỗi 20 ms (50 Hz)

//Chân I2C của MPU6050
#define PIN_I2C_SDA 21
#define PIN_I2C_SCL 47

//Thông số điều khiển
#define PWM_FREQ          20000
#define PWM_BITS          10
#define TRACK_WIDTH_M     0.20f         // khoảng cách 2 bên bánh (m) - chỉnh sau
#define SIDE_SPEED_FULL   0.50f         // m/s ứng với duty 100% (ước lượng, chỉnh sau)
#define MAX_LINEAR        0.30f         // m/s
#define MAX_ANGULAR       1.50f         // rad/s
#define MIN_PWM           0.18f         // vùng chết của motor (0..1)
#define DUTY_SLEW_PER_S   2.5f          // tăng/giảm duty tối đa mỗi giây (êm hơn)
#define CMD_TIMEOUT_MS    500           // mất lệnh -> dừng

// LiDAR
#define LIDAR_BINS             360
#define LIDAR_RANGE_MIN        0.12f
#define LIDAR_RANGE_MAX        8.0f
#define LIDAR_ANGLE_SIGN       (-1.0f)
#define LIDAR_ANGLE_OFFSET_DEG 0.0f
