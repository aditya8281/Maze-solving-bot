# PID-Based Wall Following Robot

PID-based autonomous wall-following robot using Arduino and ultrasonic sensors. Features real-time wall tracking, obstacle avoidance, differential drive motor control, and smooth navigation using PID feedback correction.

---

## Features

- PID-based wall following
- Left and right wall tracking
- Obstacle avoidance
- Differential drive motor control
- Real-time speed correction
- Anti-windup PID implementation
- Serial monitor debugging
- Automatic turn decision logic

---

## Hardware Components

- Arduino Uno / Nano
- L298N Motor Driver
- HC-SR04 Ultrasonic Sensors ×3
- 2 DC Motors
- Robot chassis
- Battery pack
- Jumper wires

---

## Sensor Configuration

| Sensor | Function |
|--------|----------|
| Front Sensor | Obstacle detection |
| Left Sensor | Left wall tracking |
| Right Sensor | Right wall tracking |

---

## Motor Driver Connections

```cpp
#define ENA 6
#define IN1 8
#define IN2 9
#define ENB 5
#define IN3 3
#define IN4 4
```

---

## Ultrasonic Sensor Connections

```cpp
#define TRIG_RIGHT A2
#define ECHO_RIGHT A5

#define TRIG_LEFT 11
#define ECHO_LEFT 10

#define TRIG_FRONT A3
#define ECHO_FRONT A4
```

---

## PID Controller

The robot maintains a constant distance from walls using PID control.

### PID Equation

```math
u(t)=K_p e(t)+K_i \int e(t)dt+K_d \frac{de(t)}{dt}
```

Where:

- `P` → Current error correction
- `I` → Accumulated error correction
- `D` → Future error prediction and smoothing

---

## Working Principle

1. Ultrasonic sensors continuously measure surrounding distances.
2. The robot selects a wall to follow.
3. PID computes correction based on wall distance error.
4. Motor speeds are adjusted dynamically.
5. Front obstacles trigger automatic turning.
6. Robot resumes wall following after turning.

---

## PID Parameters

```cpp
PIDController wallPID(1.5, 0.05, 0.8, -100, 100);
```

| Parameter | Value |
|-----------|------|
| Kp | 1.5 |
| Ki | 0.05 |
| Kd | 0.8 |

---

## Features of PID Implementation

- Proportional control
- Integral control
- Derivative control
- Integral windup protection
- Output limiting
- Dynamic derivative calculation
- PID reset after turns

---

## How to Run

1. Connect all hardware components.
2. Upload the Arduino code using Arduino IDE.
3. Power the robot.
4. Open Serial Monitor at `9600 baud`.
5. Place robot near a wall and start navigation.

---

## Serial Debug Information

The robot outputs:

- Sensor readings
- PID error
- PID output
- Motor speeds
- Selected wall side

through the Serial Monitor.

---

## Future Improvements

- Maze solving algorithms
- Encoder integration
- IMU stabilization
- SLAM and localization
- Adaptive PID tuning
- ROS integration

---

## Applications

- Autonomous robotics
- Embedded systems projects
- PID control learning
- Indoor navigation robots
- Robotics competitions

---

## Author

Aditya Rathod
