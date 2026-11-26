#pragma once
#include "config.h"

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  #define PWM_ATTACH(pin, ch)       ledcAttach(pin, PWM_FREQ, PWM_BITS)
  #define PWM_WRITE(pin, ch, duty)  ledcWrite(pin, duty)
#else
  #define PWM_ATTACH(pin, ch)       do { ledcSetup(ch, PWM_FREQ, PWM_BITS); ledcAttachPin(pin, ch); } while (0)
  #define PWM_WRITE(pin, ch, duty)  ledcWrite(ch, duty)
#endif

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline float slew(float cur, float tgt, float step) {
  float d = tgt - cur; if (d > step) d = step; if (d < -step) d = -step; return cur + d;
}

class Motors {
public:
  float lastV = 0, lastW = 0;           // lệnh hiện tại (để in debug)
  float gain[4] = {MOTOR_GAIN_INIT[0], MOTOR_GAIN_INIT[1], MOTOR_GAIN_INIT[2], MOTOR_GAIN_INIT[3]};   // hệ số bù từng bánh

  void begin() {
    pinMode(PIN_STBY, OUTPUT); digitalWrite(PIN_STBY, LOW);
    for (int i = 0; i < 4; i++) {
      pinMode(MOTOR_PINS[i].in1, OUTPUT); pinMode(MOTOR_PINS[i].in2, OUTPUT);
      digitalWrite(MOTOR_PINS[i].in1, LOW); digitalWrite(MOTOR_PINS[i].in2, LOW);
      PWM_ATTACH(MOTOR_PINS[i].pwm, i);
      PWM_WRITE(MOTOR_PINS[i].pwm, i, 0);
    }
    digitalWrite(PIN_STBY, HIGH);
    lastUs = micros();
  }

  // v: m/s (tiến +), w: rad/s (quay trái +)
  void setCmd(float v, float w) {
    cmdV = clampf(v, -MAX_LINEAR, MAX_LINEAR);
    cmdW = clampf(w, -MAX_ANGULAR, MAX_ANGULAR);
    lastCmdMs = millis();
  }

  // Quay thử 1 bánh (i = 0..3) với duty (có dấu) trong ms
  void testWheel(int i, float duty, uint32_t ms) { testIdx = i; testDuty = duty; testUntil = millis() + ms; testActive = true; }
  void stopAll() { testActive = false; cmdV = cmdW = 0; lastCmdMs = 0; }

  void update() {
    uint32_t nowUs = micros(); float dt = (nowUs - lastUs) * 1e-6f; lastUs = nowUs;
    if (dt <= 0 || dt > 0.2f) dt = 0.01f;

    if (testActive) {
      if ((int32_t)(millis() - testUntil) >= 0) testActive = false;
      else { for (int i = 0; i < 4; i++) applyMotor(i, i == testIdx ? testDuty : 0.0f); return; }
    }

    float v = cmdV, w = cmdW;
    if (millis() - lastCmdMs > CMD_TIMEOUT_MS) { v = 0; w = 0; }   // failsafe
    lastV = v; lastW = w;

    // Động học vi sai: w>0 (quẹo trái) -> bánh phải nhanh hơn, bánh trái chậm/lùi
    float vL = v - w * TRACK_WIDTH_M * 0.5f;
    float vR = v + w * TRACK_WIDTH_M * 0.5f;
    float tL = vL / SIDE_SPEED_FULL, tR = vR / SIDE_SPEED_FULL;
    float m = fmaxf(fabsf(tL), fabsf(tR));
    if (m > 1.0f) { tL /= m; tR /= m; }

    float step = DUTY_SLEW_PER_S * dt;
    uL = slew(uL, tL, step); uR = slew(uR, tR, step);
    applyMotor(LF, uL); applyMotor(LR, uL);
    applyMotor(RF, uR); applyMotor(RR, uR);
  }

private:
  float cmdV = 0, cmdW = 0, uL = 0, uR = 0, testDuty = 0;
  uint32_t lastCmdMs = 0, lastUs = 0, testUntil = 0;
  int testIdx = 0; bool testActive = false;

  void applyMotor(int i, float u) {
    u = clampf(u * gain[i], -1.0f, 1.0f);
    const MotorPins &p = MOTOR_PINS[i];
    if (fabsf(u) < 0.02f) {                         // dừng (thả trôi)
      digitalWrite(p.in1, LOW); digitalWrite(p.in2, LOW); PWM_WRITE(p.pwm, i, 0); return;
    }
    float frac = MIN_PWM + (1.0f - MIN_PWM) * fabsf(u);   // bù vùng chết
    bool fwd = (u > 0) != MOTOR_INVERT[i];
    digitalWrite(p.in1, fwd ? HIGH : LOW);
    digitalWrite(p.in2, fwd ? LOW : HIGH);
    PWM_WRITE(p.pwm, i, (uint32_t)(frac * ((1 << PWM_BITS) - 1)));
  }
};
