# 🚀 Mars Rover Simulation

A full-stack ROS2 + GazeboSim Harmonic simulation of a six-wheel Mars rover, featuring autonomous navigation, LiDAR-based obstacle detection, computer vision for rock classification and terrain segmentation, and a realistic Martian environment.

![ROS2](https://img.shields.io/badge/ROS2-Jazzy-blue?logo=ros)
![Gazebo](https://img.shields.io/badge/GazeboSim-Harmonic-orange)
![C++](https://img.shields.io/badge/C%2B%2B-17-blue?logo=c%2B%2B)
![Python](https://img.shields.io/badge/Python-3.10%2B-blue?logo=python)
![License](https://img.shields.io/badge/License-Apache%202.0-green)

---

## Table of Contents

- [Overview](#overview)
- [Architecture](#architecture)
- [Package Structure](#package-structure)
- [Prerequisites](#prerequisites)
- [Installation](#installation)
- [Usage](#usage)
- [Topics](#topics)
- [Configuration](#configuration)
- [Roadmap](#roadmap)
- [Contributing](#contributing)
- [License](#license)

---

## Overview

This project simulates a six-wheeled Mars rover in a physically accurate Martian environment. It is designed as a modular ROS2 workspace you can extend with custom navigation strategies, trained vision models, or additional sensors.

**Key features:**

- Six-wheel differential drive with `ros2_control` and `diff_drive_controller`
- 16-beam LiDAR, RGB stereo camera, and IMU — all bridged to ROS2 via `ros_gz_bridge`
- Mars-accurate physics: 3.72 m/s² gravity, reddish sunlight, regolith terrain
- PCL-based obstacle detection with emergency stop feedback to the task planner
- Rock detection (HSV + contour, swappable for YOLO) and terrain segmentation
- Sequential waypoint mission execution via Nav2 action client
- Keyboard teleoperation out of the box

---

## Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                      GazeboSim Harmonic                         │
│   mars_surface.sdf  ·  gravity 3.72 m/s²  ·  Martian lighting  │
│                                                                  │
│  ┌──────────────────┐  ┌──────────┐  ┌──────────┐  ┌────────┐  │
│  │   mars_rover     │  │  LiDAR   │  │  Camera  │  │  IMU   │  │
│  │  URDF · 6 wheels │  │ 16-beam  │  │ 640×480  │  │ 100 Hz │  │
│  └──────────────────┘  └──────────┘  └──────────┘  └────────┘  │
└────────────────────────────┬────────────────────────────────────┘
                             │
                    ┌────────▼─────────┐
                    │  ros_gz_bridge   │
                    │  (topic mapping) │
                    └────┬──────┬──────┘
                         │      │
           ┌─────────────┘      └──────────────┐
           ▼                                    ▼
  ┌────────────────┐                  ┌─────────────────────┐
  │  robot_tasks   │◄─ obstacle_pose ─│    robot_vision      │
  │  rover_navigator│                 │  obstacle_detector   │
  │  waypoint_mission│                │  rock_classifier     │
  │  teleoperate   │                  │  terrain_segmenter   │
  └────────────────┘                  └─────────────────────┘
```

---

## Package Structure

```
mars_rover_ws/
└── src/
    ├── robot_description/          # URDF, meshes, ros2_control config
    │   ├── urdf/
    │   │   └── mars_rover.urdf.xacro
    │   ├── meshes/
    │   │   ├── visual/
    │   │   └── collision/
    │   ├── config/
    │   │   └── ros2_control.yaml   # diff_drive_controller params
    │   └── launch/
    │       └── display.launch.py   # RViz2 URDF preview (no Gazebo)
    │
    ├── robot_simulation/           # World file, sim launch, bridge config
    │   ├── worlds/
    │   │   └── mars_surface.sdf
    │   ├── config/
    │   │   └── ros_gz_bridge.yaml
    │   └── launch/
    │       └── simulation.launch.py
    │
    ├── robot_tasks/                # C++ navigation nodes + Python scripts
    │   ├── src/
    │   │   ├── rover_navigator.cpp     # Nav2 action client + emergency stop
    │   │   └── waypoint_mission.cpp    # Sequential goal execution
    │   ├── scripts/
    │   │   ├── teleoperate.py          # Keyboard teleoperation
    │   │   └── send_waypoints.py       # Quick goal publisher
    │   └── config/
    │       └── navigator_params.yaml
    │
    └── robot_vision/               # C++ PCL detector + Python CV nodes
        ├── src/
        │   └── obstacle_detector.cpp   # PassThrough → VoxelGrid → Clustering
        ├── scripts/
        │   ├── rock_classifier.py      # HSV + contour (swap for YOLO)
        │   └── terrain_segmentation.py # Nearest-centre pixel classifier
        └── config/
            └── vision_params.yaml
```

---

## Prerequisites

| Dependency | Version | Install |
|---|---|---|
| Ubuntu | 24.04 LTS | — |
| ROS2 | Jazzy Jalisco | [docs.ros.org](https://docs.ros.org/en/jazzy/Installation.html) |
| GazeboSim | Harmonic | [gazebosim.org](https://gazebosim.org/docs/harmonic/install_ubuntu) |
| `ros_gz` | Jazzy | `sudo apt install ros-jazzy-ros-gz` |
| `gz_ros2_control` | Jazzy | `sudo apt install ros-jazzy-gz-ros2-control` |
| Nav2 | Jazzy | `sudo apt install ros-jazzy-nav2-bringup` |
| PCL | 1.14+ | `sudo apt install libpcl-dev ros-jazzy-pcl-ros` |
| OpenCV | 4.x | `sudo apt install python3-opencv` |
| `cv_bridge` | Jazzy | `sudo apt install ros-jazzy-cv-bridge` |

---

## Installation

```bash
# 1. Clone the repository
git clone https://github.com/<your-username>/mars-rover-simulation.git
cd mars-rover-simulation

# 2. Install ROS2 dependencies
rosdep update
rosdep install --from-paths src --ignore-src -r -y

# 3. Build
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo

# 4. Source the workspace
source install/setup.bash
```

> **Tip:** Add `source ~/mars-rover-simulation/install/setup.bash` to your `~/.bashrc` so you don't need to source it every session.

---

## Usage

### Launch the simulation

```bash
ros2 launch robot_simulation simulation.launch.py
```

This starts GazeboSim, spawns the rover, activates `ros2_control` controllers, bridges all topics, and opens RViz2.

**Optional arguments:**

```bash
ros2 launch robot_simulation simulation.launch.py \
  world:=/path/to/custom.sdf \
  x_pose:=2.0 \
  y_pose:=0.0 \
  use_rviz:=true
```

### Preview the URDF (no Gazebo)

```bash
ros2 launch robot_description display.launch.py
```

### Launch the vision stack

```bash
# In a new terminal (after sourcing the workspace)
ros2 launch robot_vision vision.launch.py
```

### Teleoperate the rover

```bash
ros2 run robot_tasks teleoperate.py
```

| Key | Action |
|---|---|
| `w` | Forward |
| `s` | Backward |
| `a` | Rotate left |
| `d` | Rotate right |
| `Space` | Full stop |
| `Ctrl-C` | Exit |

### Run a waypoint mission

```bash
ros2 run robot_tasks waypoint_mission --ros-args -p use_sim_time:=true
```

Waypoints are defined in `robot_tasks/config/navigator_params.yaml` as a flat list of `[x, y, yaw_rad, ...]` triples. The rover visits them sequentially and returns home.

### Publish a quick goal

```bash
ros2 run robot_tasks send_waypoints.py
```

---

## Topics

| Topic | Message Type | Direction | Publisher |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | → rover | `robot_tasks` / teleop |
| `/odom` | `nav_msgs/Odometry` | ← rover | `ros_gz_bridge` |
| `/tf` | `tf2_msgs/TFMessage` | ← rover | `ros_gz_bridge` |
| `/lidar/points` | `sensor_msgs/PointCloud2` | ← sensor | `ros_gz_bridge` |
| `/camera/image_raw` | `sensor_msgs/Image` | ← sensor | `ros_gz_bridge` |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | ← sensor | `ros_gz_bridge` |
| `/imu/data` | `sensor_msgs/Imu` | ← sensor | `ros_gz_bridge` |
| `/joint_states` | `sensor_msgs/JointState` | ← rover | `joint_state_broadcaster` |
| `/vision/obstacle_pose` | `geometry_msgs/PoseStamped` | ← vision | `obstacle_detector` |
| `/vision/detections3d` | `vision_msgs/Detection3DArray` | ← vision | `obstacle_detector` |
| `/vision/rock_detections` | `vision_msgs/Detection2DArray` | ← vision | `rock_classifier` |
| `/vision/terrain_segmented` | `sensor_msgs/Image` | ← vision | `terrain_segmenter` |
| `/vision/filtered_cloud` | `sensor_msgs/PointCloud2` | ← vision | `obstacle_detector` |

---

## Configuration

### Rover controller — `robot_description/config/ros2_control.yaml`

```yaml
diff_drive_controller:
  ros__parameters:
    wheel_separation: 0.64      # metres
    wheel_radius:     0.10
    linear.x.max_velocity:   1.0   # m/s
    angular.z.max_velocity:  1.5   # rad/s
```

### Obstacle detector — `robot_vision/config/vision_params.yaml`

```yaml
obstacle_detector:
  ros__parameters:
    danger_distance:   1.50   # metres — triggers emergency stop
    cluster_tolerance: 0.30
    min_height:        0.10   # above ground
```

### Waypoints — `robot_tasks/config/navigator_params.yaml`

```yaml
waypoint_mission:
  ros__parameters:
    waypoints: [3.0, 0.0, 0.0,    # x, y, yaw (rad)
                5.0, 5.0, 1.5708,
                0.0, 5.0, 3.1416,
                0.0, 0.0, 0.0]    # return home
```

---

## Roadmap

- [ ] SLAM integration (`slam_toolbox`)
- [ ] Nav2 full stack with costmaps
- [ ] Custom rover mesh (`.dae` / `.obj`)
- [ ] YOLO-based rock detection model
- [ ] Arm / sample collection mechanism
- [ ] Dust storm particle effect
- [ ] Multi-rover coordination
- [ ] ROS2 bag recording launch profile

---

## Contributing

Pull requests are welcome. For major changes, please open an issue first to discuss what you'd like to change.

1. Fork the repo
2. Create a feature branch: `git checkout -b feature/my-feature`
3. Commit your changes: `git commit -m 'Add some feature'`
4. Push to the branch: `git push origin feature/my-feature`
5. Open a Pull Request

Please ensure your code passes `ament_lint` before submitting.

---

## License

Distributed under the [Apache 2.0 License](LICENSE).