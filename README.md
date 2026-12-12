# ESP32 Quadcopter Flight Controller

A quadcopter flight controller built on a single **ESP32**. There is no separate radio receiver and no phone app: the ESP32 creates its own WiFi network and serves a two-joystick controller web page that works in any phone browser.

> **Status:** built and bench-tested (sensor, tilt directions, controller page, motor mapping, failsafes). **Not yet flight-tested.** One issue is still being diagnosed (see *Known issues*).

## Features

- **Phone as controller.** The ESP32 runs a WiFi access point (`ESP-DRONE`) and a web page at `http://192.168.4.1` with two touch joysticks, ARM, KILL and a live Tune panel. Control packets travel over a WebSocket at about 30 per second.
- **Flight loop at 250 Hz** on core 1. WiFi and the web server run on core 0 so they never stall the control loop.
- **IMU sensor fusion.** MPU-9250 family over I2C. A complementary filter combines gyro and accelerometer, with the accelerometer ignored while the drone is being shaken, and ±180° wrap handling.
- **Cascaded control.** An angle P loop feeds a rate PID loop for roll and pitch, plus a yaw rate loop. Gains can be tuned live from the phone.
- **Quad-X motor mixer** with desaturation, so the differences between motors (the actual control) are kept when one motor hits full throttle.
- **Any IMU mounting.** The `orientation_finder` sketch works out how the sensor is mounted from gravity and prints three lines to paste into the flight code. Compile-time checks reject an invalid mapping.
- **Safety systems.**
  - Failsafe: motors cut if no phone packet arrives for 400 ms.
  - Motors cut if the phone disconnects.
  - Crash cutoff when tilted past 70°.
  - Motors cut if the IMU stops responding.
  - KILL always wins.
  - Arming is refused unless the throttle is low, the drone is level and the link is fresh.
  - The page and the serial monitor show **why** the drone last disarmed.

## Hardware

| Part | Notes |
|---|---|
| ESP32 DevKit (38-pin) | Flight controller and WiFi |
| MPU-9250 / 6500 / 9255 IMU | I2C address 0x68 or 0x69 |
| 4 × A2212 1000 Kv brushless motors | |
| 4 × brushless ESCs | |
| 3S LiPo battery | |
| Status LED + 220 Ω resistor | Optional |

### Wiring

| Signal | ESP32 pin |
|---|---|
| IMU SDA | D23 (GPIO23) |
| IMU SCL | D22 (GPIO22) |
| IMU VCC / GND | 3V3 / GND |
| ESC front-left signal | D25 |
| ESC front-right signal | D26 |
| ESC rear-left signal | D32 |
| ESC rear-right signal | D33 |
| Status LED (through 220 Ω) | D27 |
| All ESC grounds | GND (shared with the ESP32) |

The ESP32 can be powered from **one** ESC's 5 V (BEC) wire into `VIN`. Do not connect that wire while USB is plugged in.

### Motor layout (top view, front up)

```
 FL (CW)    FR (CCW)
      \      /
      /      \
 RL (CCW)   RR (CW)
```

## Software setup

1. Install **Arduino IDE 2** and the **esp32** board package (Boards Manager). Select **ESP32 Dev Module**.
2. Install the **WebSockets** library by Markus Sattler (version 2.6.1 or newer) from the Library Manager.
3. Put each sketch in its **own folder** with the same name as the `.ino` file, one `.ino` per folder. If you downloaded the files with a `_1` suffix, rename them first.

| Sketch | Purpose |
|---|---|
| `i2c_scanner` | Lists devices on the I2C bus. Use it to confirm the IMU is wired correctly. |
| `orientation_finder` | Detects how the IMU is mounted and prints the three mounting lines. |
| `esp32_quadcopter` | The flight firmware. |

### Bring-up order (props OFF until the last step)

1. Run `i2c_scanner`. It should find a device at `0x68`.
2. Run `orientation_finder`. Follow the on-screen steps and paste its three `const int ...` lines under `IMU MOUNTING` in `esp32_quadcopter.ino`.
3. Flash `esp32_quadcopter`. With the drone flat and still, open the Serial Monitor at 115200 baud. Roll and pitch should read about 0.
4. Tilt test. Lifting the front must make `pitch` go positive. Lowering the right side must make `roll` go positive.
5. Join the WiFi network `ESP-DRONE`, open `http://192.168.4.1`, and test ARM and KILL.
6. Connect the battery, props off. Arm, add a little throttle, and tilt each corner. The motor on the lowered corner must speed up. Check the spin directions (FL CW, FR CCW, RL CCW, RR CW).
7. Failsafe test: with the motors turning, turn off the phone WiFi. The motors must stop within about half a second.
8. Only then fit the props, and do hop tests outdoors on grass with everyone at least 5 m away.

Change `AP_PASS` in the firmware before you use the drone anywhere other than your own bench.

## Known issues

- Disarming when the throttle is raised on ESC-supplied power is still being diagnosed. The page now reports the reason (link lost, IMU failure, tilt cutoff, and so on), which narrows it down.
- Gains are untuned starting values, so the first flights are expected to be twitchy.
- No GPS, barometer or altitude hold. It is flown by sight.

## Safety

Spinning propellers can cause serious injury. Test with the props off. Keep the KILL button within reach. Never fly indoors or near people.
