#pragma once
#include "config.h"

// Gói: 0xAA 0x55 | CT | LSN | FSA(2) | LSA(2) | CS(2) | LSN x Si(2)
class YdlidarX2 {
public:
  float ranges[LIDAR_BINS];          // vòng quét hoàn chỉnh gần nhất (m), INFINITY = không có điểm
  float scanTime = 0.15f;            // thời gian 1 vòng (s)
  uint32_t bytesRx = 0, goodPackets = 0, badPackets = 0;   // chẩn đoán

  void begin(HardwareSerial &s) { ser = &s; clearBins(); lastRevMs = millis(); }

  // Đọc hết byte đang có; trả true khi vừa hoàn thành 1 vòng quét (đã chép vào ranges[])
  bool poll() {
    bool done = false;
    while (ser->available()) {
      uint8_t b = ser->read(); bytesRx++;
      switch (st) {
        case 0: if (b == 0xAA) st = 1; break;
        case 1: if (b == 0x55) { st = 2; idx = 0; } else st = (b == 0xAA) ? 1 : 0; break;
        case 2:
          hdr[idx++] = b;
          if (idx == 8) {
            uint8_t lsn = hdr[1];
            if (lsn == 0 || lsn > MAX_LSN) st = 0; else { need = lsn * 2; idx = 0; st = 3; }
          }
          break;
        case 3:
          pay[idx++] = b;
          if (idx == need) { if (process()) done = true; st = 0; }
          break;
      }
    }
    return done;
  }

private:
  static const int MAX_LSN = 100;
  HardwareSerial *ser = nullptr;
  float bins[LIDAR_BINS];
  uint8_t st = 0, idx = 0, need = 0, hdr[8], pay[MAX_LSN * 2];
  uint32_t lastRevMs = 0; bool haveData = false;

  void clearBins() { for (int i = 0; i < LIDAR_BINS; i++) bins[i] = INFINITY; }

  bool process() {
    uint8_t ct = hdr[0], n = hdr[1];
    uint16_t fsa = hdr[2] | (hdr[3] << 8), lsa = hdr[4] | (hdr[5] << 8), cs = hdr[6] | (hdr[7] << 8);
    uint16_t calc = 0x55AA ^ (uint16_t)(ct | (n << 8)) ^ fsa ^ lsa;
    for (int i = 0; i < n; i++) calc ^= (uint16_t)(pay[2 * i] | (pay[2 * i + 1] << 8));
    if (calc != cs) { badPackets++; return false; }         // sai checksum -> bỏ gói
    goodPackets++;

    bool complete = false;
    if (ct & 0x01) {                                        // gói "zero": bắt đầu vòng mới
      uint32_t now = millis();
      if (haveData) { memcpy(ranges, bins, sizeof(ranges)); scanTime = (now - lastRevMs) * 0.001f; complete = true; }
      lastRevMs = now; clearBins(); haveData = true;
    }

    float aF = (fsa >> 1) / 64.0f, aL = (lsa >> 1) / 64.0f;
    float diff = aL - aF; if (diff < 0) diff += 360.0f;
    for (int i = 0; i < n; i++) {
      float d = (pay[2 * i] | (pay[2 * i + 1] << 8)) / 4.0f;   // mm
      if (d <= 0) continue;
      float a = aF + (n > 1 ? diff * i / (n - 1) : 0.0f);
      a += atanf(21.8f * (155.3f - d) / (155.3f * d)) * 57.29578f;   // hiệu chỉnh góc của X2
      float deg = LIDAR_ANGLE_SIGN * a + LIDAR_ANGLE_OFFSET_DEG;
      deg = fmodf(deg, 360.0f); if (deg < 0) deg += 360.0f;
      int bin = (int)(deg * (LIDAR_BINS / 360.0f) + 0.5f); if (bin >= LIDAR_BINS) bin -= LIDAR_BINS;
      float r = d * 0.001f;
      if (r < LIDAR_RANGE_MIN || r > LIDAR_RANGE_MAX) continue;
      if (r < bins[bin]) bins[bin] = r;
    }
    return complete;
  }
};
