<div align="center">

# Line Follower with Obstacle Avoidance

### PID line tracking and an ultrasonic sensor that looks both ways

**Phan Van Hoang Anh**<br><sub>Ho Chi Minh City University of Technology and Education (HCMUTE)</sub>

<p>
<img src="https://img.shields.io/badge/Arduino-firmware-00878F?style=flat-square&logo=arduino&logoColor=white" alt="Arduino: firmware">
<img src="https://img.shields.io/badge/Control-PID-2C5364?style=flat-square" alt="Control: PID">
<img src="https://img.shields.io/badge/Filter-Kalman-6A3D9A?style=flat-square" alt="Filter: Kalman">
<img src="https://img.shields.io/badge/CAD-Inventor-F48024?style=flat-square" alt="CAD: Inventor">
</p>

</div>

---

<p align="center"><img src="assets/line_follower_robot.jpg" width="78%" alt="The robot: infrared sensor bar at the front and an ultrasonic sensor on a servo"></p>

## TL;DR

The robot follows a line at speed. When something blocks the way, it stops, scans left and right, drives around the obstacle on the freer side and returns to the line.

## Method

```mermaid
stateDiagram-v2
  [*] --> Follow
  Follow --> Scan: obstacle within 18 cm
  Scan --> Follow: path is clear again
  Scan --> Bypass: choose the freer side
  Bypass --> Follow: line found
```

**Line tracking.** Five infrared sensors give a discrete error from −4 to +4. A PID controller changes the speed difference between the wheels.

| $K_p$ | $K_i$ | $K_d$ | Base speed |
|---|---|---|---|
| 27 | 0.009 | 350 | 140 of 255 |

**Obstacle sensing.** A scalar Kalman filter smooths the ultrasonic distance. A servo turns the sensor to compare free space on both sides.

## Quick start

1. Open `PID_avoidancing/PID_avoidancing.ino` in the Arduino IDE and upload it.
2. Tune `kp` first, then `kd`, and add a small `ki` only if needed.

| Function | Pins |
|---|---|
| IR sensors | A0–A4 |
| Motor PWM | 9, 10 |
| Motor direction | 7, 11, 12, 13 |
| Ultrasonic trigger, echo | 6, 5 |
| Servo | 8 |

## Repository structure

| Path | Purpose |
|---|---|
| `PID_avoidancing/` | Line following with obstacle bypass |
| `PIDcode/`, `pid_v2/`, `line_robot/` | Earlier versions |
| `Mica_cut/` | DXF files for laser cutting |
| `*.ipt`, `*.iam`, `*.dwg`, `*.pdf` | CAD parts, assemblies and drawings |
| `Báo cáo xe dò line/` | Project report, in Vietnamese |
| `Line_Follower_with_Obstacle_Avoiding_Robot-main/` | Third-party reference project |

---

<div align="center"><sub>Maintained by <a href="https://github.com/hoanganhidi0822">Phan Van Hoang Anh</a> · Questions and bug reports are welcome in Issues.</sub></div>
