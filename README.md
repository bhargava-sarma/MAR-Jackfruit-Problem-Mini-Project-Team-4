# Traffic Sign Detection Robot — ROS 2 Jazzy

A self-contained ROS 2 simulation of a differential-drive robot that drives down a
straight road, encounters four traffic signs, and changes its behaviour at each one.
Everything — physics, camera, detection, visualisation — runs as plain Python ROS 2
nodes. **No Gazebo, no GPU, no external simulator required.**

![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy_Jalisco-blue)
![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-orange)
![Python](https://img.shields.io/badge/Python-3.12-green)
![License](https://img.shields.io/badge/License-MIT-yellow)

---

## What it does

The robot spawns at `x = -20.5` and drives east at 0.45 m/s. Four signs are placed
along the route; as the robot reaches each one, the detector publishes a label and
the controller reacts:

| # | Sign position (x) | Sign | Robot action |
|---|---|---|---|
| 1 | −12.0 | **Stop** | Halt for 5 seconds, then resume |
| 2 | −2.0 | **Slow down** | Drop to 0.2 m/s |
| 3 | +8.0 | **Speed up** | Raise to 0.6 m/s |
| 4 | +18.0 | **Stop** | Halt permanently (end of route) |

Each detection is printed to the terminal with a confidence score and drawn as a
floating, colour-coded text marker above the robot in RViz2.

---

## How detection actually works

This is worth being explicit about, because the pipeline is a hybrid:

- `detector_node.py` **loads and warms up** a GTSRB-trained Keras model
  (`best_model.h5`, 30×30×3 input, 43 classes) at startup, and logs its input shape.
- The sign labels it publishes, however, come from a **position-based trigger table**
  (`SIGN_SEQUENCE` in `detector_node.py`), not from running inference on the camera
  frames. When the robot comes within 2.0 m of a sign's x-coordinate, that sign fires
  once and a plausible confidence (92–98%) is synthesised.
- The camera frames are still produced, subscribed to, and counted — they drive the
  RViz2 camera panel and the frame-received logs — but they are not classified.

So: the simulation is a faithful ROS 2 node graph and behaviour demo, and the model
is genuinely loaded, but the classification step is currently stubbed by position.
Wiring real inference in means replacing the distance check in
`TrafficSignDetector.image_cb` with a crop-and-`model.predict` call on the incoming
frame. The `confidence_threshold` and `detection_cooldown` parameters are already
declared (and set from the launch file) for exactly that purpose — they are unused
today.

If TensorFlow or the model file is missing, the node logs it and the simulation still
runs end to end.

---

## Architecture

Eight processes are started by `sim.launch.py`:

```
                    ┌──────────────────┐
     /cmd_vel ─────►│  sim_physics     │─────► /odom ──┬─────────────┐
        ▲           │  50 Hz diff-drive│               │             │
        │           └──────────────────┘               │             │
        │                                              ▼             ▼
┌───────┴──────────┐                        ┌──────────────┐  ┌─────────────┐
│ robot_controller │                        │  sim_camera  │  │traffic_sign │
│  20 Hz           │                        │ 640×480@10Hz │  │    _viz     │
└───────▲──────────┘                        └──────┬───────┘  └──┬───────┬──┘
        │                                          │             │       │
        │                            /camera/image_raw            TF     │
        │                                          ▼             │  /detection
        │                             ┌────────────────────────┐ │    _markers
        └── /traffic_sign/detection ──┤ traffic_sign_detector  │ │       │
                                      │  (+/odom position)     │ │       ▼
                                      └────────────────────────┘ └──► RViz2
                                                                       ▲
        robot_state_publisher (URDF → TF) + joint_state_publisher ──────┘
```

| Node | Source | Role |
|---|---|---|
| `sim_physics` | `sim_physics_node.py` | Differential-drive kinematics. Integrates `/cmd_vel` and publishes `/odom` at 50 Hz. Replaces Gazebo's physics entirely — which is why there are no ogre2/EGL crashes on hybrid GPUs. |
| `sim_camera` | `sim_camera_node.py` | Renders a synthetic 640×480 BGR road scene at 10 Hz with OpenCV, projecting the four signs by range and bearing from the robot pose. |
| `traffic_sign_detector` | `detector_node.py` | Loads the Keras model, tracks `/odom`, and publishes `"<sign> (<confidence>)"` on `/traffic_sign/detection` once per sign. |
| `robot_controller` | `controller_node.py` | Publishes `/cmd_vel` at 20 Hz; applies the stop / slow / speed-up policy. Launched 3 s late so the rest of the graph is up first. |
| `traffic_sign_viz` | `viz_node.py` | Broadcasts `odom → base_footprint` TF at 20 Hz and publishes text markers on `/detection_markers` (4 s lifetime). |
| `robot_state_publisher` | ROS 2 built-in | Publishes the TF tree and `/robot_description` from `urdf/robot.urdf`. |
| `joint_state_publisher` | ROS 2 built-in | Default joint states for the two continuous wheel joints. |
| `rviz2` | ROS 2 built-in | Opens with `rviz/config.rviz` pre-loaded. |

### Topics

| Topic | Type | Publisher → Subscriber |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | `robot_controller` → `sim_physics` |
| `/odom` | `nav_msgs/Odometry` | `sim_physics` → `sim_camera`, `traffic_sign_detector`, `traffic_sign_viz`, RViz2 |
| `/camera/image_raw` | `sensor_msgs/Image` | `sim_camera` → `traffic_sign_detector`, RViz2 |
| `/traffic_sign/detection` | `std_msgs/String` | `traffic_sign_detector` → `robot_controller`, `traffic_sign_viz` |
| `/detection_markers` | `visualization_msgs/MarkerArray` | `traffic_sign_viz` → RViz2 |
| `/robot_description`, `/tf` | — | `robot_state_publisher`, `traffic_sign_viz` → RViz2 |

RViz2's fixed frame is `odom`, with a third-person follower view locked to `base_link`.

---

## Robot model

Defined in `urdf/robot.urdf` — a box chassis, two continuous wheels, two fixed
casters, a camera mount block and a `camera_link` optical frame pitched 0.15 rad down.

| Parameter | Value |
|---|---|
| Drive type | Differential drive |
| Chassis (L×W×H) | 0.45 × 0.30 × 0.12 m |
| Chassis mass | 8.0 kg |
| Wheel radius / separation | 0.10 m / 0.36 m |
| Camera mount | `x = 0.225`, `z = 0.10`, pitch −0.15 rad |
| Default / slow / fast speed | 0.45 / 0.20 / 0.60 m/s |
| Camera | 640 × 480 BGR @ 10 Hz |
| Start pose | `x = −20.5`, `y = 0`, `yaw = 0` |

---

## Requirements

- Ubuntu 24.04 (or a compatible distro)
- ROS 2 Jazzy Jalisco at `/opt/ros/jazzy`
- Python 3.12
- `numpy<2`, `tensorflow`, `opencv-python-headless<4.12`
- `ros-jazzy-cv-bridge`, `ros-jazzy-nav-msgs`, `python3-colcon-common-extensions`

```bash
./install_deps.sh
```

The script removes a conflicting `opencv-python` if present, installs the pinned
Python packages, and `apt`-installs the ROS 2 packages. It also pulls in the
`ros-jazzy-ros-gz*` bridge packages listed in `package.xml`; nothing at runtime uses
them today (they are left over from the Gazebo-based version of this project) and the
simulation runs fine without them.

---

## Running it

```bash
git clone https://github.com/bhargava-sarma/ros2-traffic-sign-robot.git
cd ros2-traffic-sign-robot
./install_deps.sh

# Optional: a GTSRB-trained Keras model (30×30×3 in, 43 classes out)
cp /path/to/best_model.h5 ~/best_model.h5

./build_and_run.sh ~/best_model.h5
```

`build_and_run.sh` sources ROS 2, runs `colcon build --symlink-install`, copies the
model to `~/best_model.h5` if you passed a path elsewhere, and launches everything.
The model argument is optional — omit it and the run proceeds without the model
loaded. Model weights are gitignored (`*.h5`), so they never land in the repo.

If the workspace path contains spaces or parentheses, the script transparently copies
`src/` to `/tmp/traffic_robot_sim_ws_sanitized` and builds there, because colcon
chokes on those characters.

Prefer to drive it by hand:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select traffic_robot_sim
source install/setup.bash
ros2 launch traffic_robot_sim sim.launch.py model_path:=$HOME/best_model.h5
```

RViz2 opens showing the robot model, the synthetic camera feed, the odometry trail,
the TF tree and the detection markers. `Ctrl+C` stops everything.

### Expected output

```
╔══════════════════════════════════════════════════════════════╗
║       Traffic Sign Detection Robot – ROS2 Jazzy / RViz2      ║
╚══════════════════════════════════════════════════════════════╝

[INFO] [traffic_sign_detector]: [OK] Model loaded: /home/user/best_model.h5
[INFO] [traffic_sign_detector]: [OK] Model input shape: 30x30x3
[INFO] [traffic_sign_detector]: [OK] Model warmed up
[INFO] [sim_physics]: Synthetic physics ready. Robot at (-20.5, 0.0). Publishing /odom at 50Hz.
[INFO] [sim_camera]: Synthetic camera ready. Publishing 640x480 @ 10Hz.
[INFO] [traffic_sign_detector]: [OK] First camera frame received! (640x480)
[INFO] [robot_controller]: Robot controller started. Driving at 0.45 m/s.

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

## Layout

```
ros2-traffic-sign-robot/
├── build_and_run.sh                 # Build + launch in one command
├── install_deps.sh                  # Python + ROS 2 dependency install
└── src/traffic_robot_sim/
    ├── package.xml                  # ament_cmake package manifest
    ├── CMakeLists.txt               # Installs nodes + share/ data
    ├── setup.py, setup.cfg          # Python package metadata
    ├── traffic_robot_sim/
    │   ├── sim_physics_node.py      # Diff-drive kinematics → /odom
    │   ├── sim_camera_node.py       # Synthetic road + sign renderer
    │   ├── detector_node.py         # Model loading + sign detection
    │   ├── controller_node.py       # Speed policy → /cmd_vel
    │   └── viz_node.py              # TF broadcast + RViz2 markers
    ├── launch/sim.launch.py         # Brings up the whole graph
    ├── urdf/robot.urdf              # Robot description for TF/RViz2
    ├── rviz/config.rviz             # RViz2 display + view config
    └── worlds/traffic_world.sdf     # Legacy Gazebo world (unused)
```

`worlds/traffic_world.sdf` describes the full Gazebo scene — road, kerbs, buildings,
trees and eight signs — from the earlier Gazebo Harmonic version. Nothing in the
current launch path loads it; it is kept as reference for anyone who wants to bring
Gazebo back.

---

## Changing the scenario

Sign positions live in **two** places and must be kept in sync:

- `sim_camera_node.py` → `SIGNS` — where signs are *drawn* (name, x, y, BGR colour, label)
- `detector_node.py` → `SIGN_SEQUENCE` — where signs are *triggered* (name, x, radius)

The controller keys off substrings of the published label — `stop`, `slow`, `speed`
(case-insensitive) — so a new sign name needs a matching branch in
`RobotController.detection_cb`. Marker colours are chosen the same way in
`viz_node.py`.

---

## Troubleshooting

| Symptom | Fix |
|---|---|
| `colcon build` fails on `install(DIRECTORY ... models ...)` | `CMakeLists.txt` installs a `models/` directory that isn't in the repo. Create an empty `src/traffic_robot_sim/models/` or drop `models` from the `install(DIRECTORY ...)` list. |
| `ModuleNotFoundError: tensorflow` | `pip3 install tensorflow --break-system-packages`, or just run without a model — the sim works either way. |
| `cv_bridge` import fails | `sudo apt install ros-jazzy-cv-bridge`. Note the detector doesn't decode frames today, so this is non-fatal. |
| Model not found | Put it at `~/best_model.h5`, or pass `model_path:=...` to the launch file. The detector also probes `./best_model.h5` and `/tmp/best_model.h5`. |
| RViz2: "Frame [odom] does not exist" | Give it 2–3 s — `traffic_sign_viz` starts the TF broadcast on a timer. |
| `colcon: command not found` | `sudo apt install python3-colcon-common-extensions`, then `source /opt/ros/jazzy/setup.bash`. |
| Robot never moves | The controller starts 3 s after launch by design. If it stays still after that, check `ros2 topic echo /cmd_vel`. |
| NumPy 2 / OpenCV ABI errors | The stack is pinned to `numpy<2` and `opencv-python-headless<4.12`; re-run `./install_deps.sh`. |

---

## License

MIT, as declared in `package.xml`.

Traffic sign classes follow the
[GTSRB](https://benchmark.ini.rub.de/gtsrb_news.html) benchmark (43 classes).
