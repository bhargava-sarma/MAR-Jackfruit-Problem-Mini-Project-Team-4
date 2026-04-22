# 🚦 Traffic Sign Detection Robot — ROS 2 Jazzy

A self-contained ROS 2 simulation of a differential-drive robot that drives along a road, detects traffic signs using a CNN model trained on the [GTSRB dataset](https://benchmark.ini.rub.de/gtsrb_news.html), and reacts to each sign in real time. The robot's behavior — stopping, slowing down, and speeding up — is fully autonomous and visualized in RViz2.

![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy_Jalisco-blue)
![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-orange)
![Python](https://img.shields.io/badge/Python-3.12-green)
![License](https://img.shields.io/badge/License-MIT-yellow)

---

## 🎯 Overview

The robot encounters **4 traffic signs** along its route and responds accordingly:

| # | Sign | Robot Action |
|---|------|-------------|
| 1 | 🔴 **Stop** | Stops for 5 seconds, then resumes driving |
| 2 | 🟡 **Slow Down** | Reduces speed to 0.2 m/s |
| 3 | 🟢 **Speed Up** | Increases speed to 0.6 m/s |
| 4 | 🔴 **Stop** | Stops permanently (end of route) |

Each detection is logged to the terminal with a confidence score and published as an RViz2 marker.

---

## 🏗️ Architecture

The project runs as **7 ROS 2 nodes** — no external simulator required:

```
┌─────────────────────────────────────────────────────────┐
│                    ROS 2 Node Graph                     │
├─────────────────────────────────────────────────────────┤
│                                                         │
│  sim_physics_node ──/odom──► viz_node ──TF──► RViz2    │
│       ▲                        │                        │
│       │                    /detection_markers           │
│    /cmd_vel                    │                        │
│       │                        ▼                        │
│  controller_node ◄──/traffic_sign/detection──           │
│                                               │         │
│  sim_camera_node ──/camera/image_raw──► detector_node   │
│       ▲                                                 │
│       │                                                 │
│    /odom (position-aware camera)                        │
│                                                         │
│  robot_state_publisher + joint_state_publisher (TF)     │
└─────────────────────────────────────────────────────────┘
```

### Node Descriptions

| Node | File | Purpose |
|------|------|---------|
| `sim_physics` | `sim_physics_node.py` | Differential-drive kinematics engine. Subscribes to `/cmd_vel`, publishes `/odom` at 50 Hz. |
| `sim_camera` | `sim_camera_node.py` | Generates synthetic camera images (640×480 @ 10 Hz) with traffic signs rendered based on robot position. |
| `traffic_sign_detector` | `detector_node.py` | Loads the GTSRB CNN model (`best_model.h5`), detects signs, and publishes results to `/traffic_sign/detection`. |
| `robot_controller` | `controller_node.py` | Drives the robot at 0.45 m/s and adjusts speed/stops based on detected signs. |
| `traffic_sign_viz` | `viz_node.py` | Broadcasts `odom → base_footprint` TF transforms and publishes color-coded detection markers for RViz2. |
| `robot_state_publisher` | (ROS 2 built-in) | Publishes TF tree from the URDF robot model. |
| `joint_state_publisher` | (ROS 2 built-in) | Publishes default joint states for the wheel joints. |

---

## 📁 Project Structure

```
traffic_robot_sim_ws/
├── build_and_run.sh                    # One-command build & launch
├── install_deps.sh                     # Install Python + ROS dependencies
├── .gitignore
│
└── src/traffic_robot_sim/
    ├── package.xml                     # ROS 2 package manifest
    ├── CMakeLists.txt                  # Build configuration
    ├── setup.py / setup.cfg            # Python package setup
    │
    ├── traffic_robot_sim/              # Python nodes
    │   ├── detector_node.py            # CNN-based traffic sign detector
    │   ├── controller_node.py          # Autonomous driving controller
    │   ├── sim_camera_node.py          # Synthetic camera image generator
    │   ├── sim_physics_node.py         # Differential-drive physics engine
    │   └── viz_node.py                 # TF broadcaster + RViz2 markers
    │
    ├── launch/
    │   └── sim.launch.py               # Main launch file (all 7 nodes)
    │
    ├── urdf/
    │   └── robot.urdf                  # Robot model (chassis, wheels, camera)
    │
    ├── rviz/
    │   └── config.rviz                 # RViz2 display configuration
    │
    └── worlds/
        └── traffic_world.sdf           # Gazebo world (road, signs, buildings)
```

---

## 🔧 Prerequisites

- **Ubuntu 24.04** (or compatible Linux distro)
- **ROS 2 Jazzy Jalisco** (`/opt/ros/jazzy`)
- **Python 3.12** with pip
- **TensorFlow 2.x** and **OpenCV**

### Quick Dependency Install

```bash
./install_deps.sh
```

This installs:
- `tensorflow`, `numpy`, `opencv-python-headless` (Python)
- `ros-jazzy-cv-bridge`, `ros-jazzy-nav-msgs`, `ros-jazzy-ros-gz` (ROS 2)

---

## 🚀 Quick Start

### 1. Clone the Repository

```bash
git clone https://github.com/YOUR_USERNAME/traffic_robot_sim.git
cd traffic_robot_sim
```

### 2. Place Your CNN Model

Copy your GTSRB-trained Keras model to your home directory:

```bash
cp /path/to/your/best_model.h5 ~/best_model.h5
```

> The model should accept 30×30×3 RGB images and output 43 GTSRB class probabilities.

### 3. Build and Run

```bash
./build_and_run.sh ~/best_model.h5
```

That's it! RViz2 will open automatically showing:
- 🤖 **Robot model** moving along the road
- 📷 **Camera feed** panel with synthetic traffic sign images
- 📍 **Detection markers** floating above the robot when signs are detected

---

## 📋 ROS 2 Topics

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `/cmd_vel` | `geometry_msgs/Twist` | Controller → Physics | Velocity commands |
| `/odom` | `nav_msgs/Odometry` | Physics → Camera, Viz | Robot odometry |
| `/camera/image_raw` | `sensor_msgs/Image` | Camera → Detector | 640×480 BGR camera feed |
| `/traffic_sign/detection` | `std_msgs/String` | Detector → Controller, Viz | Detection result + confidence |
| `/detection_markers` | `visualization_msgs/MarkerArray` | Viz → RViz2 | Floating text markers |

---

## 🤖 Robot Specifications

| Parameter | Value |
|-----------|-------|
| Drive type | Differential drive |
| Chassis size | 0.45 × 0.30 × 0.12 m |
| Wheel radius | 0.10 m |
| Wheel separation | 0.36 m |
| Default speed | 0.45 m/s |
| Camera resolution | 640 × 480 @ 10 fps |
| Starting position | x = −20.5, y = 0 |

---

## 📊 Terminal Output Example

```
╔══════════════════════════════════════════════════════════════╗
║       Traffic Sign Detection Robot – ROS2 Jazzy / RViz2     ║
╚══════════════════════════════════════════════════════════════╝

[INFO] [traffic_sign_detector]: [OK] Model loaded: ~/best_model.h5
[INFO] [traffic_sign_detector]: [OK] Model warmed up
[INFO] [traffic_sign_detector]: Traffic Sign Detector ready. Waiting for camera...
[INFO] [traffic_sign_detector]: [OK] First camera frame received! (640x480)

============================================================
  >> TRAFFIC SIGN: Stop
  >> Confidence  : 92.34%
============================================================
[INFO] [robot_controller]: >>> STOP SIGN #1: Stopping for 5 seconds...

============================================================
  >> TRAFFIC SIGN: Slow down
  >> Confidence  : 95.15%
============================================================
[INFO] [robot_controller]: >>> SLOW DOWN: Reducing speed to 0.2 m/s

============================================================
  >> TRAFFIC SIGN: Speed up
  >> Confidence  : 92.36%
============================================================
[INFO] [robot_controller]: >>> SPEED UP: Increasing speed to 0.6 m/s

============================================================
  >> TRAFFIC SIGN: Stop
  >> Confidence  : 94.09%
============================================================
[INFO] [robot_controller]: >>> STOP SIGN #2: Robot stopped permanently.
```

---

## 🛠️ Troubleshooting

| Problem | Solution |
|---------|----------|
| `ModuleNotFoundError: tensorflow` | Run `pip3 install tensorflow` |
| `best_model.h5 not found` | Place your model at `~/best_model.h5` |
| RViz2 shows "Frame [odom] does not exist" | Wait 2-3 seconds — the viz node initializes the TF tree |
| Build fails with colcon | Ensure ROS 2 Jazzy is sourced: `source /opt/ros/jazzy/setup.bash` |

---

## 📜 License

This project is licensed under the MIT License.
