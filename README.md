# Arduino Nano 3-Axis Gimbal

3-axis stabilization prototype using **Arduino Nano**, **MPU6050 (DMP)**, and **3 micro servos** (Yaw, Pitch, Roll), with deadband filtering and per-axis EMA smoothing.

## Demo Video
- Watch demo: `<PASTE_YOUTUBE_UNLISTED_OR_DRIVE_LINK>`

## Circuit Schematic
![Circuit Schematic](circuit_schematic.png)

## Components Used
- **Arduino Nano** – Main controller handling MPU6050 DMP interrupts and PWM servo signals.
- **MPU6050 IMU Module** – 6-axis motion sensor for Yaw/Pitch/Roll estimation.
- **3x Micro Servos** – Actuators for Yaw, Pitch, and Roll stabilization.
- **Gimbal Frame & Base Enclosure** – Brackets/arms and housing box with power switch.
- **Power Supply & Wiring** – External regulated 5V rail for servos with common GND, plus I2C/signal wires.

## Pin Connections
| Signal / Component | Arduino Nano Pin |
| --- | --- |
| MPU6050 INT | D2 |
| Servo Pitch | D3 |
| Servo Roll | D5 |
| Servo Yaw | D6 |
| MPU6050 SDA | A4 |
| MPU6050 SCL | A5 |

## Calibration & Tuning Notes
- Keep the gimbal still during warm-up calibration (300 samples).
- Tune `DEADBAND_*`, `ALPHA_*`, `TRIM_*`, and `*_RANGE` in the `.ino` sketch to reduce drift/jitter.
- Power servos from an external 5V source with a shared ground.