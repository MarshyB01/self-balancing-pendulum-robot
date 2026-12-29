# Self-Balancing Pendulum Robot

An inverted pendulum robot built for my Math IA. An MPU6050 measures tilt, and a PID loop on an ESP32-S3 drives two stepper motors to keep the robot upright.

![Self-balancing robot](images/selfbalancing.jpg)

## About this code
This is a rewritten version of the firmware for the same hardware, not the original sketch from the build. The control loop was tested in simulation, but this version has not been run on the robot yet. Pins and wheel size are defaults to check first.

## How it works
1. A complementary filter combines the gyro and accelerometer into a tilt angle, 200 times a second.
2. The PID loop turns the tilt error into a wheel speed.
3. A small speed correction leans the robot back against its motion so it doesn't drift.
4. A timer interrupt generates the step pulses.

The motors turn on after the robot is held upright for half a second, and cut off past 35 degrees.

## Hardware
| Part | Default GPIO |
|---|---|
| Left A4988: STEP, DIR | 4, 5 |
| Right A4988: STEP, DIR | 6, 7 |
| Both A4988: ENABLE | 15 |
| MPU6050: SDA, SCL | 8, 9 |

Also 2x NEMA 17 motors. The code assumes 1/8 microstepping (MS1 and MS2 high) and 65 mm wheels.

## Tuning
Requires ESP32 Arduino core 3.x. Send commands at 115200 baud: `p3.0`, `i40`, `d0.05`, `v0.04`.

- Check directions first with the wheels off the ground: leaning forward should drive the wheels forward. If not, flip `TILT_SIGN`.
- If the robot creeps one way, trim it with `o`, in degrees, such as `o0.5`.
- Keep `i` above 9.81, or it can't hold itself up.

Part of [my portfolio](https://marshyb01.github.io/).
