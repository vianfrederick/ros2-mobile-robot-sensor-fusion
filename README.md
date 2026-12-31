# ROS 2 Mobile Robot: Control and Sensor Fusion in Simulation

A simulation-only ROS 2 project on a TurtleBot3 in Gazebo. The goal is to build the core software of a mobile robot myself: closed-loop control, state estimation (sensor fusion with an EKF) and navigation, and to back every design decision with recorded data and plots.

**Status:** Phase 0 (foundations and closed-loop control) completed. Phase 1 (LiDAR and mapping) next.

---

## Environment

- Ubuntu 22.04, ROS 2 Humble, Python 3.10
- Gazebo Classic 11 with TurtleBot3 (burger) simulation
- matplotlib for analysis

## Repository structure

```
mobile_robot_ws/
├── src/robot_controller/        ROS 2 Python package
│   └── robot_controller/
│       ├── circle_driver.py     open-loop velocity commands
│       ├── drive_distance.py    first closed loop: drive a set distance using odometry
│       ├── heading_monitor.py   quaternion → yaw conversion check
│       ├── go_to_point.py       P-controller with saturation and acceleration limits
│       ├── run_recorder.py      records /odom and /cmd_vel to CSV
│       └── utils.py             shared helpers (quaternion_to_yaw, normalize_angle)
├── analysis/plot_run.py         plots a recorded run (path, distance, speeds)
└── docs/images/                 figures used in this README
```

## Nodes

| Node | Purpose | Key parameters |
|---|---|---|
| `circle_driver` | Publishes constant `Twist` commands, stops the robot safely on shutdown | `linear_speed`, `angular_speed` |
| `drive_distance` | Drives a set distance from wherever the robot starts, using `/odom` | `target_distance`, `linear_speed` |
| `heading_monitor` | Logs the robot's yaw, converted from the odometry quaternion | — |
| `go_to_point` | Turns towards a goal and drives there: P-control on distance and heading, with saturation and acceleration limits | `goal_pose_x/y`, `kp_linear`, `kp_angular`, `max_linear_speed`, `max_angular_speed`, `max_linear_acceleration`, `max_angular_acceleration`, `goal_tolerance`, `angle_tolerance` |
| `run_recorder` | Records time, x, y, yaw and the latest commands to CSV, one row per odometry message | `output_file` |

## How to run

```bash
# dependencies
sudo apt install ros-humble-turtlebot3* ros-humble-gazebo-ros-pkgs python3-matplotlib

# build
git clone https://github.com/vianfrederick/ros2-mobile-robot-sensor-fusion.git mobile_robot_ws
cd mobile_robot_ws  
mkdir -p data
colcon build --symlink-install
source install/setup.bash
export TURTLEBOT3_MODEL=burger
```

Each in its own terminal (source the workspace in each):

```bash
# 1. simulation
ros2 launch turtlebot3_gazebo empty_world.launch.py

# 2. recorder (start before the controller)
ros2 run robot_controller run_recorder --ros-args -p output_file:=data/run.csv

# 3. controller
ros2 run robot_controller go_to_point --ros-args -p goal_pose_x:=1.0 -p goal_pose_y:=1.0

# 4. after the run (stop the recorder with Ctrl+C first)
python3 analysis/plot_run.py data/run.csv
```

---

## Phase 0 results

### 1. Closed-loop control: `go_to_point`

The controller turns on the spot while the heading error is large, then drives while steering, with:

- **P-control:** speed proportional to the remaining distance, turning rate proportional to the heading error
- **Saturation:** speeds clamped to robot limits (0.2 m/s, 1.0 rad/s)
- **Acceleration limits:** commands may change by at most `a_max · Δt` per control step (10 Hz)
- **Safe shutdown:** a zero command is always published on exit (`try/finally`), so the robot never keeps driving after the node stops

![Path and distance to goal](docs/images/path_and_distance.png)

### 2. The model predicts the measured behaviour

Close to the goal, the P-controller gives `ds/dt = −Kp·s`, so the distance decays exponentially: `s(t) = s₀·e^(−Kp·t)`. Combined with saturation (constant speed while `Kp·s > v_max`, i.e. above 0.4 m) and the exponential heading correction, this predicts the run time:

| Goal tolerance | Predicted time | Measured time | Final error |
|---|---|---|---|
| 0.05 m | 11.29 s | 11.38 s | 4.9 cm |
| 0.01 m | 14.51 s | 14.47 s | 1.0 cm |

- The saturation boundary was predicted at 0.40 m and measured at 0.39 m.
- On a log scale, the final approach is a straight line. Its slope gives **Kp ≈ 0.53**, measured from the robot's motion alone (actual value 0.5).
- Trade-off: a 5× tighter tolerance costs about 3 s, because a pure P-controller slows down exponentially near the goal.

![Distance to goal, log scale](docs/images/distance_log.png)

### 3. Acceleration limits

Comparing commanded and actual speeds (computed from odometry) showed that **every sudden step in a command caused a transient**: the robot overshot the commanded turning speed, and starting to drive kicked its heading sideways.

| | Without limits | `a_max` = 0.5 m/s² (linear), 2.0 rad/s² (angular) | `a_max` = 0.1 m/s² (linear) |
|---|---|---|---|
| Turning-speed overshoot | +31 % | ≈ +6 % | ≈ +6 % |
| Heading kick at drive start | 1.16 rad/s | 0.65 rad/s | 0.59 rad/s |
| Time from turn start to stop | 11.2 s | 11.4 s | 12.3 s |

**Chosen: 0.5 m/s².** It removed most of the turning overshoot and halved the heading kick for 0.2 s of extra time. A 5× gentler limit barely reduced the kick further, added about 1 s, and caused a small periodic heading disturbance during the whole (longer) acceleration phase.

| Without acceleration limits | With acceleration limits (0.5 m/s²) |
|---|---|
| ![No ramp](docs/images/speeds_no_ramp.png) | ![Ramp 0.5](docs/images/speeds_ramp_0.5.png) |

![Ramp 0.1](docs/images/speeds_ramp_0.1.png)

### Known issues and observations

- **Heading kick when starting from standstill** (≈ 0.6 rad/s spike, corrected by the controller within about 0.5 s). A 5× smaller first command step and a 5× smaller acceleration jump barely changed it, which points to the simulator's behaviour at the standstill transition rather than to acceleration or jerk.
- **Lurch after stopping** (≈ 1.2 cm, a speed spike of ≈ 0.17 m/s). The recorded command is already zero at that moment, and acceleration limits don't change it, so the cause lies after the controller (simulated wheel contact, or the odometry itself).
- Not tested, deliberately: whether the kick comes from starting to drive while still rotating. "Stop rotating before driving" doesn't match normal driving behaviour, so it wasn't pursued.
- Both effects will be checked against Gazebo's ground truth in Phase 2, to see whether they are real motion or odometry errors.

### Design decisions

- **Separate recorder node:** works for any controller, since it only listens to `/odom` and `/cmd_vel`.
- **Safety stop is never ramped:** normal motion is smoothed, but a stop on shutdown is immediate.
- **Angles are always normalised** to [−π, π], so the robot turns the short way (e.g. +172.7° instead of −187.3°).

---

## Roadmap

- [x] **Phase 0:** ROS 2 foundations, closed-loop control, recording and analysis
- [ ] **Phase 1:** world with obstacles, LiDAR, mapping (SLAM) and navigation (Nav2)
- [ ] **Phase 2:** noisy odometry and IMU, my own **EKF** node, compared with ground truth and `robot_localization`
- [ ] **Phase 3:** controller designed in **MATLAB/Simulink**, connected via ROS 2, compared with the P-controller
- [ ] **Phase 4:** own robot designed in **SolidWorks**, exported to URDF

## Author

Vian Frederick (www.linkedin.com/in/vian-frederick-035b74157)

## License

MIT
