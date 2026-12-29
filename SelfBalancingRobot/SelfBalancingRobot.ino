// Self-balancing inverted pendulum robot
// ESP32-S3 + MPU6050 + 2x NEMA 17 on A4988 drivers
//
// Requires the ESP32 Arduino core 3.x. No extra libraries.
// Pins and dimensions below are defaults: change them to match the robot.

#include <Wire.h>
#include "soc/gpio_struct.h"
#include "BalanceController.h"

// ---------------- Pins (step pins must be below GPIO 32) ----------------
const int LEFT_STEP = 4;
const int LEFT_DIR = 5;
const int RIGHT_STEP = 6;
const int RIGHT_DIR = 7;
const int DRIVER_ENABLE = 15;  // A4988 ENABLE, active LOW
const int SDA_PIN = 8;
const int SCL_PIN = 9;

// ---------------- Mechanics ----------------
const float WHEEL_RADIUS_M = 0.0325f;
const float STEPS_PER_REV = 200.0f * 8.0f;  // 1/8 microstepping (MS1, MS2 HIGH)
const float STEPS_PER_METRE = STEPS_PER_REV / (2.0f * PI * WHEEL_RADIUS_M);
const bool LEFT_REVERSED = false;
const bool RIGHT_REVERSED = true;  // motors face opposite ways

// ---------------- IMU ----------------
const uint8_t MPU_ADDR = 0x68;
const float GYRO_SCALE = 65.5f;  // LSB per deg/s at +/-500 deg/s
const float TILT_SIGN = 1.0f;    // set to -1 if leaning forward reads negative
float gyroBias = 0;
float tiltOffset = 0;            // rad, trim with the 'o' command

// ---------------- Timing and safety ----------------
const uint32_t LOOP_US = 5000;         // 200 Hz control loop
const uint32_t STEP_TICK_HZ = 25000;   // step generator
const float START_ANGLE = 0.052f;      // 3 deg: motors engage when held upright
const float FALL_ANGLE = 0.61f;        // 35 deg: motors cut off

BalanceController controller;
TiltFilter tiltFilter;
bool balancing = false;
uint32_t uprightSince = 0;
uint32_t lastLoopUs = 0;

// ---------------- Step generator (runs in a timer interrupt) ----------------
hw_timer_t* stepTimer = nullptr;
volatile uint32_t phaseIncrement = 0;
uint32_t phase = 0;
bool pulseHigh = false;
const uint32_t STEP_MASK = (1UL << LEFT_STEP) | (1UL << RIGHT_STEP);

void IRAM_ATTR onStepTick() {
  if (pulseHigh) {
    GPIO.out_w1tc = STEP_MASK;
    pulseHigh = false;
  }
  uint32_t next = phase + phaseIncrement;
  if (next < phase) {  // counter wrapped: time for one step
    GPIO.out_w1ts = STEP_MASK;
    pulseHigh = true;
  }
  phase = next;
}

void setWheelSpeed(float metresPerSecond) {
  bool forward = metresPerSecond >= 0;
  digitalWrite(LEFT_DIR, forward != LEFT_REVERSED);
  digitalWrite(RIGHT_DIR, forward != RIGHT_REVERSED);
  float stepsPerSecond = fabsf(metresPerSecond) * STEPS_PER_METRE;
  phaseIncrement = (uint32_t)(stepsPerSecond / STEP_TICK_HZ * 4294967296.0f);
}

// ---------------- MPU6050 ----------------
bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

int16_t readWord() {
  int high = Wire.read();
  int low = Wire.read();
  return (int16_t)((high << 8) | low);
}

// Assumes the sensor's X axis points forward and Z points up.
bool readImu(float& accelAngle, float& rate) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;

  int16_t ax = readWord();
  int16_t ay = readWord();
  int16_t az = readWord();
  readWord();  // temperature
  readWord();  // gyro X
  int16_t gy = readWord();
  readWord();  // gyro Z

  accelAngle = TILT_SIGN * atan2f(-(float)ax, sqrtf((float)ay * ay + (float)az * az));
  rate = TILT_SIGN * (gy / GYRO_SCALE) * DEG_TO_RAD;
  return true;
}

void haltWithError(const char* message) {
  digitalWrite(DRIVER_ENABLE, HIGH);
  while (true) {
    Serial.println(message);
    delay(1000);
  }
}

void stopBalancing() {
  balancing = false;
  uprightSince = 0;
  setWheelSpeed(0);
  digitalWrite(DRIVER_ENABLE, HIGH);
  controller.reset();
}

// ---------------- Serial tuning: p3.0  i40  d0.05  v0.04  o0.5 (degrees) ----------------
void handleSerial() {
  if (!Serial.available()) return;
  char command = Serial.read();
  float value = Serial.parseFloat();
  switch (command) {
    case 'p': controller.gains.kp = value; break;
    case 'i': if (value > 0) controller.gains.ki = value; break;
    case 'd': controller.gains.kd = value; break;
    case 'v': controller.gains.kv = value; break;
    case 'o': tiltOffset = value * DEG_TO_RAD; break;
    default: return;
  }
  Serial.printf("kp=%.3f ki=%.3f kd=%.3f kv=%.3f offset=%.2f deg\n",
                controller.gains.kp, controller.gains.ki, controller.gains.kd,
                controller.gains.kv, tiltOffset * RAD_TO_DEG);
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(5);

  pinMode(DRIVER_ENABLE, OUTPUT);
  digitalWrite(DRIVER_ENABLE, HIGH);  // motors off until upright
  pinMode(LEFT_STEP, OUTPUT);
  pinMode(LEFT_DIR, OUTPUT);
  pinMode(RIGHT_STEP, OUTPUT);
  pinMode(RIGHT_DIR, OUTPUT);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  bool ok = writeRegister(0x6B, 0x01);  // wake up, use gyro clock
  ok = ok && writeRegister(0x1A, 0x03);  // 44 Hz low-pass filter
  ok = ok && writeRegister(0x1B, 0x08);  // +/-500 deg/s
  ok = ok && writeRegister(0x1C, 0x00);  // +/-2 g
  if (!ok) haltWithError("MPU6050 not found");

  Serial.println("Keep the robot still: calibrating gyro...");
  delay(500);
  float accelAngle = 0, rate = 0, sum = 0;
  for (int i = 0; i < 500; i++) {
    if (!readImu(accelAngle, rate)) haltWithError("MPU6050 read failed");
    sum += rate;
    delay(2);
  }
  gyroBias = sum / 500.0f;
  tiltFilter.reset(accelAngle);

  stepTimer = timerBegin(1000000);
  timerAttachInterrupt(stepTimer, &onStepTick);
  timerAlarm(stepTimer, 1000000 / STEP_TICK_HZ, true, 0);

  Serial.println("Ready. Hold the robot upright to start.");
  lastLoopUs = micros();
}

void loop() {
  uint32_t now = micros();
  if (now - lastLoopUs < LOOP_US) return;
  float dt = (now - lastLoopUs) * 1e-6f;
  lastLoopUs = now;

  float accelAngle, rate;
  if (!readImu(accelAngle, rate)) {
    stopBalancing();
    return;
  }
  rate -= gyroBias;
  float tilt = tiltFilter.update(accelAngle, rate, dt) - tiltOffset;

  if (!balancing) {
    // Start only after being held upright for half a second.
    if (fabsf(tilt) > START_ANGLE) {
      uprightSince = 0;
    } else if (uprightSince == 0) {
      uprightSince = millis() | 1;
    } else if (millis() - uprightSince > 500) {
      controller.reset();
      digitalWrite(DRIVER_ENABLE, LOW);
      balancing = true;
    }
  } else if (fabsf(tilt) > FALL_ANGLE) {
    stopBalancing();
  } else {
    setWheelSpeed(controller.update(tilt, rate, dt));
  }

  handleSerial();

  static uint32_t lastPrint = 0;
  if (millis() - lastPrint > 200) {
    lastPrint = millis();
    Serial.printf("tilt=%.2f deg  %s\n", tilt * RAD_TO_DEG,
                  balancing ? "balancing" : "waiting");
  }
}
