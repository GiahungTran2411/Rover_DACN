#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "config.h"
#include "ydlidar_x2.h"
#include "motors.h"
#include "imu_mpu6050.h"

YdlidarX2 lidar;
Motors motors;
Mpu6050 imu;
WiFiUDP udp, cmdUdp;
static uint8_t pkt[8 + LIDAR_BINS * 2];
static uint16_t seq = 0, iseq = 0;
static uint32_t sentScans = 0, cmdRx = 0;
static float drive_gain(int);
static const char *WHEEL_NAME[4] = {"1=Trai-truoc (LF)", "2=Trai-sau (LR)", "3=Phai-truoc (RF)", "4=Phai-sau (RR)"};

static void put16(int off, uint16_t v) { pkt[off] = v & 0xFF; pkt[off + 1] = v >> 8; }

void connectWifi() {
  Serial.printf("[WiFi] Ket noi '%s' ", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED) {
    delay(500); Serial.print(".");
    if (millis() - t0 > 20000) { Serial.println("\n[WiFi] THAT BAI (chi ho tro 2.4GHz)"); t0 = millis(); WiFi.disconnect(); WiFi.begin(WIFI_SSID, WIFI_PASS); }
  }
  Serial.print("\n[WiFi] OK, IP ESP32 = "); Serial.println(WiFi.localIP());
}

static uint32_t localUntil = 0; static float localV = 0, localW = 0;

void printParams() {
  Serial.printf("[PARAM] he so bu: LF %.3f LR %.3f RF %.3f RR %.3f | TRACK %.3f m | SIDE_SPEED_FULL %.2f | MIN_PWM %.2f\n",
                drive_gain(0), drive_gain(1), drive_gain(2), drive_gain(3), TRACK_WIDTH_M, SIDE_SPEED_FULL, MIN_PWM);
}

void runCmd(const char *line) {
  char cmd[12] = ""; float a = 0, b = 0;
  int k = sscanf(line, "%11s %f %f", cmd, &a, &b);
  if (k <= 0) return;
  if (strlen(cmd) == 1 && cmd[0] >= '1' && cmd[0] <= '4') {
    Serial.printf("[TEST] Banh %s quay TIEN 1.2 s\n", WHEEL_NAME[cmd[0] - '1']);
    motors.testWheel(cmd[0] - '1', 0.5f, 1200);
  } else if (!strcmp(cmd, "t") && k >= 2) {
    localV = a; localW = (k >= 3) ? b : 0; localUntil = millis() + 3000;
    Serial.printf("[TEST] Chay v=%.2f w=%.2f trong 3 s\n", localV, localW);
  } else if (!strcmp(cmd, "g") && k >= 3 && a >= 1 && a <= 4) {
    motors.gain[(int)a - 1] = clampf(b, 0.3f, 1.5f); printParams();
  } else if (!strcmp(cmd, "s")) { motors.stopAll(); localUntil = 0; Serial.println("[TEST] Dung"); }
  else if (!strcmp(cmd, "p")) printParams();
  else if (!strcmp(cmd, "c")) { motors.stopAll(); localUntil = 0; Serial.println("[IMU] Hieu chuan gyro 2 s - GIU XE DUNG YEN..."); float b = imu.calibrate(); Serial.printf("[IMU] xong, bias gyro Z = %.5f rad/s\n", b); }
  else if (!strcmp(cmd, "y")) Serial.printf("[IMU] yaw=%.1f do | gz=%.3f rad/s | bias Z=%.5f | accel z=%.2f | %s\n", imu.yaw * 57.29578f, imu.gz, imu.biasZ(), imu.az, imu.ok ? "OK" : "KHONG DOC DUOC");
  else Serial.println("Lenh: 1..4 | t <v> <w> | g <banh 1-4> <he so> | s | p | c | y");
}

void handleSerial() {
  static char buf[48]; static uint8_t n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { buf[n] = 0; n = 0; runCmd(buf); }
    else if (n < sizeof(buf) - 1) buf[n++] = c;
  }
}

void handleCmdUdp() {
  int n = cmdUdp.parsePacket();
  while (n > 0) {
    uint8_t b[32];
    int len = cmdUdp.read(b, sizeof(b));
    if (len >= 12 && (b[0] | (b[1] << 8)) == 0xC3D4) {
      float v, w; memcpy(&v, b + 4, 4); memcpy(&w, b + 8, 4);
      if (isfinite(v) && isfinite(w)) { motors.setCmd(v, w); cmdRx++; }
    }
    n = cmdUdp.parsePacket();
  }
}

static float drive_gain(int i) { return motors.gain[i]; }

static void sendImu() {
  uint8_t b[32];
  uint16_t sq = iseq++;
  b[0] = 0x1B; b[1] = 0x1B; b[2] = sq & 0xFF; b[3] = sq >> 8;      // magic 0x1B1B (little-endian), seq
  float f[7] = {imu.yaw, imu.gx, imu.gy, imu.gz, imu.ax, imu.ay, imu.az};
  memcpy(b + 4, f, 28);
  udp.beginPacket(PC_IP, SCAN_PORT); udp.write(b, sizeof(b)); udp.endPacket();
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  motors.begin();                                        // động cơ dừng ngay khi khởi động
  if (imu.begin()) { Serial.println("[IMU] Hieu chuan gyro 2 s - GIU XE DUNG YEN..."); float b = imu.calibrate(); Serial.printf("[IMU] OK, bias gyro Z = %.5f rad/s\n", b); }
  else Serial.println("[IMU] KHONG thay MPU6050 (kiem tra 3.3V, GND, SDA=GPIO21, SCL=GPIO47)");
  Serial1.setRxBufferSize(4096);
  Serial1.begin(115200, SERIAL_8N1, PIN_LIDAR_RX, PIN_LIDAR_TX);
  lidar.begin(Serial1);
  connectWifi();
  cmdUdp.begin(CMD_PORT);
  Serial.printf("[UDP ] Gui LiDAR toi %s:%d | Nhan lenh o cong %d\n", PC_IP, SCAN_PORT, CMD_PORT);
  printParams();
  Serial.println("[READY] Go p + Enter xem thong so. Dat xe xuong san, thu: t 0.2 0 (di thang 3 s)");
}

void loop() {
  static uint32_t lastImuUs = 0, lastMoveMs = 0, tImuSend = 0;
  static uint32_t tStat = 0, tWifi = 0;

  handleSerial();
  handleCmdUdp();
  if (millis() < localUntil) motors.setCmd(localV, localW);
  motors.update();

  // IMU: đọc ~100 Hz; "đứng yên" = không có lệnh chạy trong >= 1 s
  if (fabsf(motors.lastV) > 0.005f || fabsf(motors.lastW) > 0.005f) lastMoveMs = millis();
  uint32_t nowUs = micros();
  if (imu.ok && nowUs - lastImuUs >= 10000) {
    float dt = (nowUs - lastImuUs) * 1e-6f; lastImuUs = nowUs;
    if (dt > 0.1f) dt = 0.01f;
    imu.update(dt, millis() - lastMoveMs > 1000);
  }
  if (imu.ok && millis() - tImuSend >= IMU_SEND_MS && WiFi.status() == WL_CONNECTED) { tImuSend = millis(); sendImu(); }

  if (lidar.poll()) {
    put16(0, 0xA55A); put16(2, seq++);
    put16(4, (uint16_t)(lidar.scanTime * 1000.0f)); put16(6, LIDAR_BINS);
    for (int i = 0; i < LIDAR_BINS; i++) {
      float r = lidar.ranges[i];
      put16(8 + 2 * i, isfinite(r) ? (uint16_t)(r * 1000.0f) : 0);
    }
    if (WiFi.status() == WL_CONNECTED) {
      udp.beginPacket(PC_IP, SCAN_PORT); udp.write(pkt, sizeof(pkt)); udp.endPacket();
      sentScans++;
    }
  }

  if (millis() - tWifi > 5000) { tWifi = millis(); if (WiFi.status() != WL_CONNECTED) { Serial.println("[WiFi] mat ket noi, thu lai..."); WiFi.reconnect(); } }

  if (millis() - tStat > 2000) {
    tStat = millis();
    Serial.printf("[STAT] lidar %u goi tot, %u loi | gui %u vong | lenh nhan %u (v=%.2f w=%.2f) | WiFi %s %d dBm\n",
                  lidar.goodPackets, lidar.badPackets, sentScans, cmdRx, motors.lastV, motors.lastW,
                  WiFi.status() == WL_CONNECTED ? "OK" : "MAT", WiFi.RSSI());
  }
  delay(1);
}
