# Terra Incognita: Autonomous Mapping Robot

**Event:** IPSC IT Fest 2026, The Doon School (8-10 December 2026)  
**School:** The Hyderabad Public School, Begumpet  
**Team members:** Soham Gogineni, Aahan Modi

## Contents

1. [Overview](#1-overview)
2. [System Architecture](#2-system-architecture)
3. [Hardware and Connections](#3-hardware-and-connections)
4. [Uploading the Code](#4-uploading-the-code-once-before-the-run)
5. [Starting and Stopping](#5-starting-and-stopping)
6. [Viewing the Path](#6-viewing-the-path)
7. [Obstacle Avoidance Algorithm](#7-obstacle-avoidance-algorithm)
8. [Path Tracking Algorithm](#8-path-tracking-algorithm)
9. [Web Interface](#9-web-interface)
10. [Tuning Parameters](#10-tuning-parameters)
11. [Pre-run Test Checklist](#11-pre-run-test-checklist)
12. [Troubleshooting](#12-troubleshooting)
13. [Limitations and Future Work](#13-limitations-and-future-work)

## 1. Overview

The robot explores a 3 m x 3 m arena on its own, avoiding obstacles with an ultrasonic sensor. A separate ESP32 module estimates the path travelled and shows it live on a laptop or phone.

| File | Board | Function |
|---|---|---|
| `Terra_Incognita_Final_5_12.ino` | Arduino | Drives the motors and avoids obstacles |
| `ESP32_3m_Arena_Path_Tracker_final_5_12.ino` | ESP32 | Estimates position and serves the live map |

## 2. System Architecture

```mermaid
flowchart LR
    US[Ultrasonic sensor] --> A[Arduino] --> MD[Motor driver] --> M[Left and right motors]
    IMU[MPU6050] -- I2C --> E[ESP32] -- Wi-Fi --> B[Browser map]
```

The two controllers run independently and do not exchange data. The tracker senses the robot's movement; it does not receive motor commands.

## 3. Hardware and Connections

- Arduino board and ESP32 development board
- MPU6050 accelerometer and gyroscope
- Ultrasonic distance sensor
- Motor driver with left and right DC motors
- Chassis, wheels, battery and sliding switch

| Arduino connection | Pin |
|---|---|
| Left motor forward / reverse | 5 / 6 |
| Right motor forward / reverse | 9 / 10 |
| Ultrasonic TRIG / ECHO | 8 / 7 |

| ESP32 connection | Setting |
|---|---|
| MPU6050 SDA / SCL | GPIO 21 / GPIO 22 |
| I2C address | 0x68 |
| Accelerometer range | ±2 g (16384 counts per g) |
| Gyroscope range | ±250°/s (131 counts per °/s) |

Mount the MPU6050 flat, component side up, so its Z axis measures turning.

## 4. Uploading the Code (once, before the run)

1. Install the Arduino IDE and the ESP32 board package, which includes `WiFi`, `WebServer` and `Wire`.
2. Open the drive sketch, select the Arduino board and port, and click **Upload**.
3. Open the tracker sketch, select the ESP32 board and port, and click **Upload**.

## 5. Starting and Stopping

1. Check the battery and wiring.
2. Keep the sliding switch **OFF**.
3. Place the robot flat, **20 cm from the left edge and 20 cm from the bottom edge**, **facing right**.
4. Turn the sliding switch **ON** and do not touch the robot.

| Controller | Start-up sequence |
|---|---|
| Arduino | Sets up pins, clears the grid, brakes, waits 0.8 s, then drives |
| ESP32 | Wakes the sensor, waits 0.5 s, takes 500 gyro samples, resets the path, starts Wi-Fi and the web server |

> **Caution:** The ESP32 needs the robot to be still while it calibrates. The Arduino's 0.8 s wait may be too short, so the robot can start moving during calibration and cause heading drift.

To stop, turn the switch **OFF**. The robot does not stop by itself, and the path is lost when the ESP32 loses power.

## 6. Viewing the Path

1. Connect to Wi-Fi `ESP32-Tracker`, password `track1234`.
2. If warned that there is no internet, stay connected.
3. Open **http://192.168.4.1**

## 7. Obstacle Avoidance Algorithm

### 7.1 Distance measurement

- Distance (cm) = echo time (µs) × 0.034 / 2.
- Three readings are taken. If the smallest is 55 cm or less it is used; otherwise the median is used.
- The echo wait is limited to 14 ms (about 238 cm). A missing echo or a reading of 2 cm or less is returned as 280 cm.

### 7.2 Decision flow

```mermaid
flowchart TD
    S([Measure distance]) --> Q1{22 cm or less,<br/>or stuck?}
    Q1 -- Yes --> R[Brake and reverse] --> E([Measure again])
    Q1 -- No --> Q2{More than 45 cm?}
    Q2 -- Yes --> F[Drive forward at scaled speed] --> E
    Q2 -- No --> L[Turn left in 40° steps, up to 160°]
    L --> Q3{More than 58 cm clear?}
    Q3 -- Yes --> E
    Q3 -- No --> TR[Turn right 60°]
    TR --> Q4{More than 58 cm clear?}
    Q4 -- Yes --> E
    Q4 -- No --> T90[Turn left 90°] --> E
```

### 7.3 Actions

| Distance ahead | Action | PWM (0-255) |
|---|---|---|
| 80 cm or more | Cruise | 100 |
| 60-79 cm | Slow | 80 |
| 46-59 cm | Slower | 60 |
| 23-45 cm | Turn on the spot | 135 |
| 22 cm or less | Reverse | 95 |

- **Reversing:** up to three 240 ms bursts, ending early once more than 32 cm is clear.
- **Stuck detection:** the distance staying at 50 cm or less for 1.8 s triggers a reverse.
- **Turn timing:** 5 ms per degree, so a 40° step lasts 200 ms.
- **During a left sweep:** if the distance drops to 22 cm or less, the robot reverses once before continuing.

### 7.4 Grid record

The Arduino keeps visit counts in a 10 x 10 grid, advancing one cell for every 850 ms of forward travel in the current heading. It starts at cell (0, 0), facing "north" in its own frame. This record is not yet used to choose the route.

## 8. Path Tracking Algorithm

**Heading** is found by adding up the corrected gyro rate over time:

```
heading = heading + (gyroZ - offset) × dt
```

**Step detection:** total acceleration is `√(ax² + ay² + az²)`. A step is counted when it rises above 1.08 g, at least 220 ms after the last one. It must fall below 0.98 g before the next.

**Position update** for each step of length L = 0.10 m:

```
X = X - L × sin(heading)
Y = Y + L × cos(heading)
```

A heading of -90° means facing right (+X), and 0° means facing up (+Y).

- Position is limited to 0.10-2.90 m on both axes.
- "Returned" is set when the estimate is within 0.15 m of the start after more than 4 steps. It stays set until reset.
- Up to 600 path points are stored. Later movement updates the marker but not the line.

## 9. Web Interface

| On screen | Meaning |
|---|---|
| Green square | Start zone |
| Blue line | Estimated path |
| Red dot | Estimated current position |
| Brown square | Central 1 m x 1 m obstacle zone (pre-drawn, not sensed) |
| Green ring | Robot has returned near the start |

The page also shows steps, distance, X, Y and heading, and refreshes about every 300 ms.

| Address | Function |
|---|---|
| `/` | Map page |
| `/data` | Live data as JSON: `x`, `y`, `steps`, `distance`, `heading`, `returned`, `path` |
| `/reset` (**Reset Path** button) | Clears the path and returns position and heading to start |
| `/calib` (**Calibrate Direction** button) | Recalibrates the gyro and sets heading to "facing right"; keeps the path |

Use both buttons only with the robot still and facing right.

## 10. Tuning Parameters

| Setting | Value | Board | Purpose |
|---|---|---|---|
| `BASE_SPEED` | 100 | Arduino | Cruise speed |
| `SAFE_DISTANCE` | 45 cm | Arduino | Distance at which turning begins |
| `CRITICAL_CLOSE_CM` | 22 cm | Arduino | Distance at which reversing begins |
| `MIN_OPEN_SPACE_CM` | 58 cm | Arduino | Clearance needed to accept a direction |
| `MS_PER_DEG_GTURN` | 5.0 | Arduino | Turn angle calibration |
| `MS_PER_CELL_30CM` | 850 ms | Arduino | Grid record timing |
| `LEFT_MOTOR_ADJUST`, `RIGHT_MOTOR_ADJUST` | 0 | Arduino | Straight-line correction |
| `stepLength` | 0.10 m | ESP32 | Distance per detected step |
| `STEP_HIGH`, `STEP_LOW` | 1.08 g, 0.98 g | ESP32 | Step sensitivity |
| `STEP_MIN_MS` | 220 ms | ESP32 | Minimum time between steps |

## 11. Pre-run Test Checklist

- [ ] Robot drives straight for 1 m
- [ ] A 160° left sweep looks close to 160°
- [ ] Robot turns before reaching a wall and a box
- [ ] Wi-Fi connects and the page opens
- [ ] Pushing the robot 1 m by hand or driving it 1 m gives a sensible distance
- [ ] Turning it left by 90° changes the heading by about +90°
- [ ] Battery is fully charged

## 12. Troubleshooting

| Problem | What to check |
|---|---|
| Robot does not move | Battery, switch, motor driver wiring |
| Robot drifts to one side | Adjust the motor trim values |
| Robot touches obstacles | Sensor firm and level; increase `SAFE_DISTANCE` |
| Web page does not open | Connected to `ESP32-Tracker`; address typed with `http://` |
| Path direction is wrong | Place facing right and still, calibrate, then reset |
| Path does not change | MPU6050 wiring; lower `STEP_HIGH` slightly |

## 13. Limitations and Future Work

**Limitations**

- The position shown is an estimate from step detection and the gyroscope, so error builds up over a long run.
- Turns are controlled by timing, so turn angles can vary slightly with battery level and floor surface.

**Possible improvements (not yet implemented)**

- Add side sensors to detect obstacles beside the robot.
- Use the grid visit counts to steer the robot towards unexplored areas.
