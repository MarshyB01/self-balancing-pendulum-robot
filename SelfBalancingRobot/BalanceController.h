#pragma once
// Balance control math, kept free of Arduino calls so it can be tested on a PC.
// Units: radians, metres, seconds.
#include <math.h>

struct BalanceGains {
  float kp = 3.0f;    // wheel speed per rad of tilt error
  float ki = 40.0f;   // must be greater than g (9.81) for the robot to stay up
  float kd = 0.05f;   // wheel speed per rad/s of tilt rate
  float kv = 0.04f;   // lean back (rad) per m/s of wheel speed, stops drifting
};

class BalanceController {
 public:
  BalanceGains gains;
  float maxSpeed = 0.7f;    // m/s
  float maxLean = 0.087f;   // rad (about 5 degrees)

  void reset() {
    integral = 0;
    speed = 0;
    filteredSpeed = 0;
  }

  // tilt > 0 means falling forward. Returns the wheel speed in m/s, forward > 0.
  float update(float tilt, float tiltRate, float dt) {
    filteredSpeed += (speed - filteredSpeed) * dt / (0.25f + dt);
    float setpoint = clampf(-gains.kv * filteredSpeed, maxLean);
    float error = tilt - setpoint;

    integral = clampf(integral + error * dt, maxSpeed / gains.ki);
    speed = clampf(gains.kp * error + gains.ki * integral + gains.kd * tiltRate,
                   maxSpeed);
    return speed;
  }

 private:
  float integral = 0;
  float speed = 0;
  float filteredSpeed = 0;

  static float clampf(float v, float limit) {
    return v > limit ? limit : (v < -limit ? -limit : v);
  }
};

// Complementary filter: gyro for fast changes, accelerometer to remove drift.
class TiltFilter {
 public:
  float angle = 0;
  void reset(float a) { angle = a; }
  float update(float accelAngle, float rate, float dt) {
    const float alpha = 0.995f;
    angle = alpha * (angle + rate * dt) + (1.0f - alpha) * accelAngle;
    return angle;
  }
};
