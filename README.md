# linebot-gazebo-sim

A Gazebo Harmonic + ROS 2 Jazzy simulation of my competition line-following robot. The controller is a C++ port of the firmware that ran on the real bot, driving a differential-drive robot that "sees" the track through a camera acting as a 5-sensor analogue IR array.

<!-- DEMO: replace with your GIF or video. A GIF renders inline on GitHub; for an mp4, drag it into the README editor on github.com and paste the link it gives you. -->
![Simulation demo](docs/images/demo.gif)

<!-- Optional: add a YouTube link instead of / next to the GIF
[Watch the full demo](https://youtu.be/XXXXXXXX)
-->

---

## Where the idea came from

This project recreates a bot I built and raced in real life.

My line follower went through two versions:

| | V1 (first robotics project) | V2 (competition bot) |
|---|---|---|
| Controller | Arduino Uno | Arduino Nano on a protoboard |
| Motor driver | L298N | TB6612FNG |
| Motors | BO motors | N20 motors |
| Sensors | 3 digital IR | 5-sensor analogue IR array |
| Control | threshold (bang-bang) | PID, calibration, intersection and shape logic |

V2 was runner-up in the line-following category at IIT Patna Celesta 2024. Its round-1 firmware is in [`sg-gupta/line-following-bot`](https://github.com/sg-gupta/line-following-bot) (`line_follow_pid_round1.ino`).

I wanted to test and tune that controller without a physical track, so I rebuilt it in simulation. This repo keeps the firmware's decision logic, and swaps the hardware for a Gazebo robot model.

<!-- PHOTO: the real bot, next to a screenshot of the sim bot -->
| Real bot (V2) | Simulated bot |
|---|---|
| ![Real bot](docs/images/real-bot.jpg) | ![Sim bot](docs/images/sim-bot.png) |

---

## What it does

- Spawns a small differential-drive robot on a line track in Gazebo.
- Reads five "IR sensors" from a downward-facing camera, scaled to the same 10-bit range as the Arduino's `analogRead`.
- Runs the same case logic as the real firmware: intersection handling, hard turns from the outer sensors, and PID from the inner sensors.
- Lets you push the bot off the line and change speed, Kp and Kd while it runs.

<!-- PHOTO: the track with the bot on it, top-down -->
![Track](docs/images/track.png)

---

## Features

- **Custom robot model.** URDF with a body, two continuous wheel joints, a caster, and collision and inertia on every link. Driven by Gazebo's DiffDrive plugin.
- **Camera as a 5-point analogue sensor array.** A 100 x 20 px camera at 30 Hz, sampled at five evenly spaced columns, mimics the IR array.
- **Gradient line.** The line edges fade smoothly instead of switching black to white, so the readings behave like real analogue IR. The fade width is one setting.
- **Controller ported from real firmware.** C++ ROS 2 node with the original structure:
  - both outer sensors on the line: intersection, drive straight, then continue or enter the shape condition
  - one outer sensor on the line: hard turn toward that side
  - centre sensor on the line: PID on the difference between the two inner sensors
  - Calibration is replaced by a fixed threshold.
- **Test track with a crossing.** The UKMARS-style half-size line test track, drawn procedurally by `make_track.py` (no image or PDF needed), so the intersection logic gets exercised on every lap.
- **Bump tool.** A small window that gives the bot a random yaw kick, to test how it recovers.
- **Live tuning window.** Sliders for speed (m/s), Kp and Kd with an Apply button. Speed scales the real-world velocity without changing the PWM values the controller was tuned with.
- **One-command launch.** Gazebo, spawn, ROS-Gazebo bridge, controller and the helper windows start together. Options are launch arguments.
- **Keyboard mode.** Switch off the controller and drive with teleop to compare.

---

## How it works

```mermaid
flowchart LR
    G[Gazebo: robot + track] -->|camera image| B[ros_gz_bridge]
    B -->|/line_camera| N[line_follower node]
    N -->|/cmd_vel| B
    B -->|Twist| G
    T[tune.py] -.->|parameters| N
    K[bump.py] -.->|torque kick| G
```

1. The camera looks straight down just ahead of the axle. Five columns of its centre row become sensors `s0` to `s4` (left to right).
2. Pixel values (0 to 255) are scaled to 0 to 1023, so a low value means "on the line", as on the Arduino.
3. The node picks a case from which sensors are on the line, computes left and right PWM values like the original code, and converts them to a velocity command.
4. DiffDrive turns that command into wheel motion.

### Controller cases

| Sensors on the line | Action |
|---|---|
| `s0` and `s4` | Intersection: go straight, then resume PID if the line continues, otherwise shape condition |
| `s0` only | Hard turn toward the `s0` side |
| `s4` only | Hard turn toward the `s4` side |
| `s2` | PID: `P = 0.05 * (s1 - s3)`, output `Kp*P + Kd*(P - prevP)` |
| none of the above | Hold the last command |

---

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic via `ros-jazzy-ros-gz`

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-teleop-twist-keyboard \
  python3-tk python3-pil python3-numpy
```

---

## Build and run

```bash
mkdir -p ~/gazebo_project_ws/src && cd ~/gazebo_project_ws/src
git clone https://github.com/sg-gupta/linebot-gazebo-sim.git linebot_sim
cd ~/gazebo_project_ws
colcon build --symlink-install --packages-select linebot_sim
source install/setup.bash
ros2 launch linebot_sim sim.launch.py
```

This opens Gazebo with the bot on the track, plus the **Bump** and **Tune** windows.

### Launch options

```bash
ros2 launch linebot_sim sim.launch.py kp:=0.8 kd:=2.2 base_pwm:=170.0   # set gains at launch
ros2 launch linebot_sim sim.launch.py teleop:=true                      # drive by keyboard
ros2 launch linebot_sim sim.launch.py bump:=false tune:=false           # no helper windows
```

### Controller parameters

| Parameter | Default | Meaning |
|---|---|---|
| `kp`, `ki`, `kd` | 0.8, 0.0, 2.2 | PID gains (taken from the real bot) |
| `base_pwm` | 170 | Base motor PWM (0 to 255) |
| `turn_slow`, `turn_fast` | 120, 60 | PWM offsets for hard turns |
| `threshold` | 555 | "On the line" level on the 10-bit scale (replaces calibration) |
| `max_speed` | 0.25 | m/s at PWM 255 |
| `wheel_sep` | 0.12 | Wheel separation, m (same as the URDF) |
| `straight_time`, `exit_turn_time` | 0.5, 0.5 | Intersection and shape-exit timers, s |

Change them live with `ros2 param set /line_follower kp 1.0`, or with the Tune window.

### Make a different track

`make_track.py` draws the floor texture straight from numbers. At the top of the file:

- `SCALE`: size of the track (2.0 by default)
- `FADE_MM`: how gradual the line edges are

```bash
cd ~/gazebo_project_ws/src/linebot_sim
python3 make_track.py
```

---

## Project layout

```
linebot_sim/
├── urdf/linebot.urdf         robot model, camera and DiffDrive plugin
├── worlds/
│   ├── track.sdf             Gazebo world
│   └── track.png             floor texture (generated)
├── launch/sim.launch.py      starts everything
├── src/line_follower.cpp     controller node
├── bump.py                   disturbance tool
├── tune.py                   live tuning window
├── make_track.py             track and gradient generator
├── CMakeLists.txt
└── package.xml
```

ROS interfaces: `/line_camera` (`sensor_msgs/Image`, from Gazebo) and `/cmd_vel` (`geometry_msgs/Twist`, to Gazebo).

---

## Differences from the real bot

- The simulated motors are identical, so one base speed replaces the real bot's separate left and right values.
- Sensor readings come from a camera and have no noise.
- Calibration is replaced by a fixed threshold.
- The track is a larger version of the standard half-size layout, because its tightest arcs are too small for this robot model.

## Ideas for next

- Add a junction layout that triggers the shape condition.
- Add sensor noise and an automatic calibration routine.
- Compare other controllers (for example a weighted-position PID) on the same track.

---

## Tech stack

ROS 2 Jazzy, Gazebo Harmonic, `ros_gz_sim`, `ros_gz_bridge`, C++17 (`rclcpp`), Python 3 (launch files, Tk windows, Pillow, NumPy), `colcon`, URDF and SDF.

## Credits

- Controller logic from my own line-following robot firmware.
- Track layout based on the half-size line-follower test track published by the UKMARS community, redrawn procedurally.

## License

MIT, see [LICENSE](LICENSE)