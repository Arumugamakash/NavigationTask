# Object-Based Navigation using AprilTag / ArUco (Without Coordinates)

Autonomous **object-based semantic navigation** for an AGV (Automated Guided Vehicle) in a ROS 2 warehouse simulation. Instead of navigating to hardcoded `(x, y)` coordinates, the robot accepts high-level semantic goals (e.g., `"box"`, `"crate"`, `"pallet"`), detects visual AprilTag markers (`tag36h11`) on warehouse objects, maps them into the global `map` frame, persists them in `~/robot_memory.json`, and either navigates directly to the nearest known instance or explores the warehouse using frontier exploration until the target is found.

---

## Table of Contents

1. [Project Objective](#project-objective)
2. [Components Used](#components-used)
3. [System Architecture & Data Flow](#system-architecture--data-flow)
4. [Step-by-Step Execution & Run Guide](#step-by-step-execution--run-guide)
5. [Expected Output](#expected-output)
6. [Troubleshooting & Notes](#troubleshooting--notes)
7. [References & Demo Videos](#references--demo-videos)

---

## Project Objective

- Launch an AGV robot in a dynamic Gazebo warehouse environment (`warehouse2.world`) with SLAM and Nav2 running.
- Run **perception** (AprilTag detection) and **navigation/exploration** simultaneously in real time.
- Convert detected marker poses from the camera optical frame (`front_camera_optical_link`) into the global `map` frame using TF2.
- Store discovered objects in an internal memory dictionary and persist them to `~/robot_memory.json` so subsequent runs or restarts can navigate directly without re-exploring.
- Handle semantic commands dynamically:
  - **Object in memory:** Select the **nearest** matching object (if multiple exist) and navigate directly via Nav2.
  - **Object not in memory:** Perform **frontier exploration** while scanning for markers; upon detection, stop exploring and navigate to the object.
- Stop at a **safe distance** from the target object to avoid collisions.

---

## Components Used

### 1. Simulation, Robot & Visualization
| Component | Purpose | Source / Location |
|---|---|---|
| **Gazebo (`ros_gz_sim` & `ros_gz_bridge`)** | Simulates the dynamic warehouse world (`warehouse2.world`), physics, sensors, and bridges Gazebo topics to ROS 2. | `launch/gazebo_launch.py` |
| **AGV / TortoiseBot URDF & Xacro** | Differential-drive robot model with LiDAR, 8 IR sensors, and a front RGB/Depth camera (`front_camera`). | `urdf/tortoisebot.urdf`, `urdf/agv.urdf.xacro` |
| **AprilTag 3D Models (`tag36h11`)** | Visual markers (`Apriltag36_11_00000` – `Apriltag36_11_00005`) attached to warehouse objects (`crate`, `box`, `pallet`, `bucket`, `bench`). | `models/Apriltag36_11_0000*` |
| **RViz2** | Visualizes the robot model, TF tree, laser scan, SLAM occupancy grid (`/map`), camera feed, and Nav2 paths. | Launched by `gazebo_launch.py` |

### 2. SLAM, Localization & Navigation
| Component | Purpose | Source / Location |
|---|---|---|
| **`slam_toolbox` (`async_slam_toolbox_node`)** | Builds the 2D occupancy grid (`/map`) and provides the `map -> odom` transform. | `launch/slam_launch.py`, `config/slam_params.yaml` |
| **Nav2 (`nav2_bringup`)** | Plans collision-free paths and executes `NavigateToPose` actions using costmaps and controllers. | `launch/navigation_launch.py`, `config/params.yaml` |
| **TF2 (`tf2_ros`, `tf2_geometry_msgs`)** | Transforms 3D tag poses from `front_camera_optical_link` to the global `map` frame (`map -> odom -> base_footprint -> base_link -> front_camera_link -> front_camera_optical_link`). | Used in `apriltag_detection.py` |

### 3. Perception & Software Stack
| Component | Purpose |
|---|---|
| **OpenCV (`cv2`) & `cv_bridge`** | Converts ROS 2 `sensor_msgs/Image` messages from `/front_camera/image` into grayscale OpenCV images. |
| **`pupil_apriltags` (`Detector`)** | Detects `tag36h11` AprilTags and estimates 3D pose `(x, y, z)` in the camera frame using camera intrinsics. |
| **Python 3 / `rclpy`** | Core ROS 2 node implementation, action clients, topic pub/sub, and JSON persistence. |

### 4. Custom ROS 2 Nodes (`object_based_naviogation` package)
| Executable (`ros2 run`) | Node Name | Role |
|---|---|---|
| `Apriltag_detections` | `apriltag_mapper_node` | Subscribes to `/front_camera/image`, detects AprilTags, maps tag IDs to object labels (`0: crate`, `1: box`, `2: pallet`, `3: box`, `4: bucket`, `5: bench`), transforms poses to `map` frame, and publishes to `/objects`. |
| `Exploration_goal` | `goal_sender` | Subscribes to `/objects`, `/semantic_goal`, `/odom`, and `/map`. Checks `~/robot_memory.json`; navigates directly to the nearest match if known, or runs frontier exploration until detected. |
| `semantic_command` | `semantic_command` | Interactive CLI node that reads user goal labels (e.g., `box`, `crate`, `pallet`, `bucket`, `bench`) and publishes them to `/semantic_goal`. |

---

## System Architecture & Data Flow

```text
  [User Input]
       │
       ▼
semantic_command ──(/semantic_goal)──► goal_sender (Exploration_goal)
                                              ▲       ▲        ▲
front_camera ──(/front_camera/image)──►       │       │        │
       │                                      │       │        │
       ▼                                      │       │        │
apriltag_mapper_node                          │       │        │
  (TF2: camera ──► map) ──(/objects)──────────┘       │        │
                                                      │        │
  /odom (robot pose) ─────────────────────────────────┘        │
  /map  (frontier detection) ──────────────────────────────────┘
       │
       ├──► Object in ~/robot_memory.json?
       │       ├── YES ─► Select nearest pose ─► Nav2 (NavigateToPose) ─► Safe Stop
       │       └── NO  ─► Frontier Exploration ─► Detect via /objects ─► Save JSON ─► Nav2
```

---

## Step-by-Step Execution & Run Guide

### Prerequisites
Ensure you have a working ROS 2 environment with:
- `ros_gz_sim` and `ros_gz_bridge`
- `slam_toolbox`
- `nav2_bringup`
- `rviz2`
- `cv_bridge`, `tf2_ros`, `tf2_geometry_msgs`
- Python packages: `opencv-python`, `numpy`, `pupil-apriltags`

### Step 1: Build and Source the Workspace
Open a terminal in the workspace root (e.g., `Evaluation5`):
```bash
colcon build
source install/setup.bash
```

> **Note:** Remember to run `source install/setup.bash` in **every new terminal** you open before running `ros2 launch` or `ros2 run`.

### Step 2: Launch Gazebo Warehouse & Robot
In **Terminal 1**, start the Gazebo simulation, robot state publisher, Gazebo-ROS bridge, and RViz2:
```bash
ros2 launch object_based_naviogation gazebo_launch.py
```

### Step 3: Launch SLAM (`slam_toolbox`)
In **Terminal 2**, start SLAM with simulation time enabled:
```bash
ros2 launch object_based_naviogation slam_launch.py use_sim_time:=true
```

### Step 4: Launch Nav2 Navigation Stack
In **Terminal 3**, start the Nav2 bringup stack:
```bash
ros2 launch object_based_naviogation navigation_launch.py use_sim_time:=true
```

### Step 5: Run the AprilTag Detection & Mapping Node
In **Terminal 4**, start the perception node to detect tags and publish global `map`-frame object coordinates on `/objects`:
```bash
ros2 run object_based_naviogation Apriltag_detections
```

### Step 6: Run the Exploration & Goal Sender Node
In **Terminal 5**, start the decision-making, memory, frontier exploration, and Nav2 goal-sending node:
```bash
ros2 run object_based_naviogation Exploration_goal
```

### Step 7: Send a Semantic Navigation Command
In **Terminal 6**, start the semantic command interface:
```bash
ros2 run object_based_naviogation semantic_command
```
When prompted (`Enter goal label:`), type a target object name such as:
- `box`
- `crate`
- `pallet`
- `bucket`
- `bench`

*(You can also send phrases like `go to box` or `go to crate` depending on the active command node configuration.)*

---

## Expected Output

### 1. Simulation & Visualization (Gazebo + RViz2)
- **Gazebo** opens `warehouse2.world` with the yellow/white TortoiseBot AGV spawned in the warehouse alongside shelves, boxes, crates, and AprilTag markers.
- **RViz2** displays the `RobotModel`, `TF` frames, red `LaserScan` points, live `Image` feed from `/front_camera/image`, and the dynamically updating `/map` occupancy grid.

### 2. AprilTag Detection & Global Mapping (`Apriltag_detections`)
When an AprilTag enters the camera's field of view, the node detects its tag ID and camera-frame pose, transforms it to the `map` frame, and logs/publishes detections on `/objects`:
```text
[object_mapper]: crate @ tag_id=0 -> Map: (0.06, -0.22)
[object_mapper]: box   @ tag_id=1 -> Map: (-0.53, -0.26)
```

### 3. Object Memory & Persistence (`Exploration_goal` & `~/robot_memory.json`)
Detected objects are deduplicated, stored in memory, and written to `~/robot_memory.json`:
```text
[object_memory]: box: 2 location(s)
[object_memory]:   [0] x=-0.53, y=-0.26
[object_memory]:   [1] x=0.07, y=-0.63

[object_memory]: crate: 1 location(s)
[object_memory]:   [0] x=-0.04, y=-0.21
```
Inside `~/robot_memory.json`, coordinates are persisted by object label (example):
```json
{
  "box": [
    [5.7303, 1.3719],
    [5.9538, 0.7033]
  ],
  "crate": [
    [1.4273, 1.4519]
  ],
  "bucket": [
    [0.8153, 3.9307]
  ]
}
```
On subsequent launches, `goal_sender` loads `~/robot_memory.json` at startup and can navigate directly to known objects without re-exploring.

### 4. Navigation & Exploration Behavior
- **Case A — Object Already Known in Memory:**
  - The robot skips exploration, computes distances to all stored locations of that object type, picks the **nearest** one, and sends a `NavigateToPose` goal to Nav2.
- **Case B — Object Not Yet in Memory:**
  - The robot enters **frontier exploration** mode, navigating to unexplored map frontiers while `Apriltag_detections` continues scanning.
  - As soon as the target object's AprilTag is detected, exploration is cancelled, the pose is saved to `~/robot_memory.json`, and the robot switches to direct navigation toward the object.
- **Safe Stopping:**
  - The robot approaches the target and stops at a safe standoff distance (configured safety offset / ~`0.3 m`–`1.0 m` depending on node settings) without colliding with the object.

---

## Troubleshooting & Notes

- **Missing `.dae` mesh files (`run.dae` / `walk.dae` not found):** Ensure `run.dae` and `walk.dae` exist in `Navigation/src/object_based_naviogation/worlds/` and that `GZ_SIM_RESOURCE_PATH` points to your workspace's `src` and `models` directories in `launch/gazebo_launch.py`.
- **`robot_description` YAML parse error:** When using Xacro in ROS 2 launch files, wrap the command output with `ParameterValue(Command(['xacro ', xacro_path]), value_type=str)`.
- **AprilTag appears completely black in Gazebo:** Verify the `<material><pbr><metal><albedo_map>` URI in the AprilTag `model.sdf` points to the correct `tag36_11_0000*.png` texture and includes `<diffuse>0.8 0.8 0.8 1</diffuse>`.

---

## References & Demo Videos

- **GitHub Repository:** [Arumugamakash/NavigationTask](https://github.com/Arumugamakash/NavigationTask)
- **Detection Demo Video:** [Zoho WorkDrive — Detection](https://workdrive.zoho.in/file/m5ua37bb01d8f010b4383b10897010b339e97)
- **Object Stored in List Demo:** [Zoho WorkDrive — List Memory](https://workdrive.zoho.in/file/a9wb725b93e3c8ca54702b8f0f1d093da9778)
- **Object Stored in JSON Demo:** [Zoho WorkDrive — JSON Memory](https://workdrive.zoho.in/file/kftieae9c6dfe7f2b4c45a5a10d984438111d)
- **Related Packages & Docs:**
  - [SaxionMechatronics/ros2-gazebo-aruco](https://github.com/SaxionMechatronics/ros2-gazebo-aruco)
  - [belalibrahim/dynamic_logistics_warehouse](https://github.com/belalibrahim/dynamic_logistics_warehouse)
  - [inomuh/agv](https://github.com/inomuh/agv)
  - [koide3/gazebo_apriltag](https://github.com/koide3/gazebo_apriltag)
  - [pupil-apriltags (PyPI)](https://pypi.org/project/pupil-apriltags/)
  - [AniArka/Autonomous-Explorer-and-Mapper-ros2-nav2](https://github.com/AniArka/Autonomous-Explorer-and-Mapper-ros2-nav2)

