# Autonomous Mobile Manipulator Using ROS 2

End-term robotics project (`STET302` - IoT & Robotics, CO4) at Vijaybhoomi School of Science and Technology: design and simulation of a custom 4-wheel mobile manipulator that autonomously navigates an indoor warehouse, detects a turquoise teal industrial cargo box, picks it up, transports it to a drop-off station, places it, and returns home.

## Main Functionalities

- **Autonomous Warehouse Navigation**: Nav2 path planning and obstacle avoidance around shelving using a SLAM Toolbox occupancy map, AMCL localization, and `collision_monitor` `PolygonStop` safety protection.
- **RGB-D Object Detection & Fine Alignment**: OpenCV HSV teal segmentation and 3D depth estimation (`base_footprint` frame), paired with LiDAR perpendicular/lateral station centering and stationary settle-verified positioning.
- **Physical Pick, Carry, and Place**: MoveIt 2 4-DOF arm planning with synchronized dual-finger gripper control and real Gazebo contact physics (`mu = 1.5` fingers, `1.2` cargo box).
- **Unified Mission State Machine**: Finite state machine (`robot_mission`) coordinating `INITIALIZE` through `MISSION_COMPLETE` and `SAFE_FAIL`.

## Technology Stack

- **OS & Middleware**: Ubuntu 24.04.5 LTS (`noble`) on WSL2, ROS 2 Jazzy
- **Simulation**: Gazebo Harmonic (`8.15.0`) via `ros_gz_sim` and `ros_gz_bridge`
- **Navigation & Mapping**: Nav2, SLAM Toolbox, AMCL, `collision_monitor`
- **Manipulation & Control**: MoveIt 2 (`OMPL`, `KDLKinematicsPlugin`), `ros2_control`, `gz_ros2_control`
- **Perception & Mission**: Python (`rclpy`, OpenCV, `cv_bridge`, `nav2_simple_commander`, `tf2_ros`)
- **Visualization**: RViz2

## Project Structure

```text
Robotics/
├── docs/
│   ├── diagrams/                  # Conceptual SVG diagrams
│   ├── PROJECT_REQUIREMENTS.md    # Mandatory course requirements
│   ├── ROBOT_DESIGN.md            # Mechanical, cargo box, and warehouse specs
│   ├── SYSTEM_ARCHITECTURE.md     # Packages, TF tree, interfaces, and mission
│   ├── DEVELOPMENT_ROADMAP.md     # Phase-by-phase plan
│   └── DEVELOPMENT_PROGRESS.md    # Verified progress log
├── ros2_ws/
│   └── src/
│       ├── robot_description/     # Modular Xacro/URDF robot and sensor model
│       ├── robot_simulation/      # Warehouse SDF, cargo box model, Gazebo launch/bridge
│       ├── robot_control/         # ros2_control diff_drive, arm, and gripper YAML
│       ├── robot_navigation/      # SLAM Toolbox, saved map, AMCL, and Nav2 config
│       ├── robot_moveit_config/   # SRDF, OMPL, KDL kinematics, station scene node
│       ├── robot_perception/      # OpenCV HSV box detector and ManipulationManager
│       ├── robot_mission/         # Autonomous mission FSM node and parameters
│       └── robot_bringup/         # Unified autonomous simulation bringup launch
├── .gitignore
└── README.md
```

## Prerequisites and Build Instructions

Requires ROS 2 Jazzy Desktop, Gazebo Harmonic (`ros_gz`), `ros2_control`, `gz_ros2_control`, Nav2, SLAM Toolbox, MoveIt 2, and OpenCV/NumPy (`ros-jazzy-*` Ubuntu 24.04 packages).

```bash
source /opt/ros/jazzy/setup.bash
cd /home/yash06/Robotics/ros2_ws
colcon build --parallel-workers 2
source install/setup.bash
```

## Autonomous Simulation Launch

Launch the complete autonomous mission with the Gazebo GUI in a single terminal:

```bash
source /opt/ros/jazzy/setup.bash
source /home/yash06/Robotics/ros2_ws/install/setup.bash
ros2 launch robot_bringup autonomous_mission.launch.py
```

Optional launch arguments:
- `use_rviz:=true`: also open RViz2 with the Nav2 display.
- `start_mission:=false`: bring up simulation, Nav2, MoveIt 2, and perception without running the mission FSM.

## Autonomous Mission Workflow

`INITIALIZE` -> `NAVIGATE_TO_PICKUP` -> `DETECT_OBJECT` -> `FINE_ALIGNMENT` -> `PICK_OBJECT` -> `VERIFY_GRASP` -> `TRANSPORT_POSE_CARRY` -> `NAVIGATE_TO_DROPOFF` -> `DROPOFF_ALIGNMENT` -> `PLACE_OBJECT` -> `VERIFY_PLACEMENT` -> `TRANSPORT_POSE_RETURN` -> `RETURN_HOME` -> `MISSION_COMPLETE` (or `SAFE_FAIL` on exhausted retries).

## Expected Demonstration Results

- Robot starts at Home `(-2.5, 0.0) m`, avoids Shelf A, and parks in front of Pickup Station.
- Robot centers on the teal cargo box, grasps it physically (`opening ~ 0.050 m`), and backs clear via odometry.
- Robot transports the box to Drop-off Station, centers via 2D LiDAR, releases the box on the `0.35 m` station top (`z ~ 0.39 m`), verifies placement via RGB-D, and returns to Home `(-2.5, 0.0) m`.
- Verified headless end-to-end duration: `3m41s` (`task-1250`).
- Verified Gazebo GUI end-to-end duration (optimized pickup): `6m10s` active mission (`201.15 s` sim time, `55.08 s` wall / `30.18 s` sim pickup phase, `task-1352`).

## Known Limitations

- **WSL2 CPU Graphics & Execution Time**: Software/integrated rendering in WSL2 runs Gazebo below real time (`~0.50-0.58x` RTF with GUI), resulting in a `~6m10s` complete GUI mission due to Nav2 progress-checker retries (`NAVIGATE_TO_PICKUP`) and close-range alignment/centering steps. A separate performance optimization target of `<= 3 min` under GUI conditions is **Pending** (to be addressed separately using Codex).
- **4-DOF Arm Orientation**: The arm supports yaw + planar reach (`position_only_ik: true`), requiring centered base alignment (`FINE_ALIGNMENT`) so parallel gripper fingers straddle the box's `0.05 m` short side cleanly.
- **Color-Based Perception**: HSV thresholding targets the turquoise teal cargo box under the simulated warehouse lighting and assumes no other teal objects on the pickup station.

## Current Status

- **Phases 0 to 11**: Completed (all functional requirements and manual Gazebo GUI verification passed; `<= 3 min` GUI performance optimization target is Pending).
