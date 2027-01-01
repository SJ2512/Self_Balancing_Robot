# Self-Balancing Robot (v1)

A two-wheel robot driven by stepper motors, running on a PCB I designed. I built it to learn control systems on real hardware.

## What works today

- Balances for more than 5 minutes with little drift.
- Survives light pushes, not violent ones.
- The firmware and controller are **AI-generated** (an Arduino version first, then this ESP-IDF port). I tuned the gains by hand and tested it.

## How it works

- The MPU6050 gives the tilt angle, through a complementary filter (alpha 0.98).
- The control loop runs at 200 Hz.
- The controller uses four gains: tilt, tilt rate, wheel speed and position. Wheel speed and position are estimated from the step commands, not measured.
- A slow auto-trim adjusts the balance angle while the robot is calm.
- The motors run at 1/16 microstepping.
- It disarms if it tilts more than 15 degrees or stays at the speed limit too long, and re-arms when held upright.
- Gains can be changed live from the serial monitor.

| Gain | Value in the code |
|---|---|
| Kp (tilt) | 18.0 |
| Kd (tilt rate) | 1.45 |
| Kv (wheel speed) | 0.65 |
| Kx (position) | 0.18 |

## Filter test

Pitch from the accelerometer alone, compared with the complementary filter, logged at 200 Hz. A higher alpha removes more of the spikes but lags slightly behind.

![Alpha comparison](matlab/alpha_comparison.png)
![With and without the filter](matlab/filter_0.98.png)

## Hardware

| Part | Details |
|---|---|
| Controller | ESP32 DevKit V1 |
| IMU | MPU6050 |
| Motors | 2 x 17HS4401 stepper |
| Drivers | 2 x A4988 |
| Battery | 12 V LiPo, 1000 mAh |
| Chassis | 3D printed in PETG |
| PCB | [my ESP32 stepper carrier board](https://github.com/SJ2512/ESP32-Based-Stepper-Controller-Board) |

Stepper 1 in the code is stepper 2 on the PCB, and the other way round.

## What I learned

- Gyro readings got noisy when the battery dropped below a certain level, so I keep it charged while tuning.
- My own ESP-IDF code ran the motors and the sensor separately, but not together. Parts that work alone can fail when combined.
- Stable balancing came from tuning on the real robot.

## What I did

- Designed, ordered, assembled and tested the PCB
- Modified and assembled the chassis
- Mathematical model, pole analysis, centre-of-mass calculation and MATLAB work. I worked through the derivation with AI, then redid it myself.
- Studied the complementary filter and hand-tuned the gains
- Wrote ESP-IDF drivers for the motors and IMU, which worked separately
- Testing and debugging

## Next

- Write my own PID controller, then LQR, and compare both with the current one
- Use the AS5600 wheel encoder (tested on its own, not in the control loop yet)
- Measure tilt error and do a measured push test

## Files

| Folder | Contents |
|---|---|
| `firmware/` | `main.c`, the ESP-IDF source |
| `matlab/` | IMU data and filter plots |
| `images/` | Photos |

## Credits

The chassis is modified from [BalancingRobot](https://gitlab.com/kloppertje/balancingrobot) by Wouter Klop, licensed [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/). I added slots and enlarged some areas.
