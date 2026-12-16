# Autonomous Mobile Manipulator Using ROS 2

End-term robotics project (`STET302` - IoT & Robotics, CO4) at Vijaybhoomi School of Science and Technology: design and simulation of a custom 4-wheel mobile manipulator that autonomously navigates an indoor warehouse, detects a turquoise teal industrial cargo box, picks it up, transports it to a drop-off station, places it, and returns home.

## Technology Stack

- **OS & Middleware**: Ubuntu 24.04.5 LTS (`noble`) on WSL2, ROS 2 Jazzy
- **Simulation**: Gazebo Harmonic (`8.15.0`) via `ros_gz`
- **Navigation & Mapping**: Nav2, SLAM Toolbox, AMCL
- **Manipulation & Control**: MoveIt 2 (`OMPL`), `ros2_control`, `gz_ros2_control`
- **Perception & Mission**: Python (`rclpy`, OpenCV, `cv_bridge`, `nav2_simple_commander`)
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
│   └── src/                       # ROS 2 packages (Phases 3 to 10)
├── .gitignore
└── README.md
```

## Current Status

- **Phase 0 (0A, 0B, 0C)**: Completed (environment audited, dependencies installed, functional tests passed).
- **Phase 1 (Planning & Architecture)**: Completed.
- **Phase 2 (Robot Mechanical Design)**: Completed.
- **Phase 3 (URDF/Xacro Robot Assembly & RViz2)**: Completed (`ros2 launch robot_description display.launch.py`).
- **Phase 4 (Gazebo Simulation Environment)**: Completed (`ros2 launch robot_simulation simulation.launch.py`).
- **Phase 5 (Robot Movement and Controllers)**: Completed (`ros2 launch robot_simulation simulation.launch.py`).
- **Phase 6 (Sensor Integration)**: Completed (2D LiDAR `/scan`, RGB-D `/camera/*`, IMU `/imu/data` verified in Gazebo).
- **Phase 7 (Autonomous Navigation using Nav2)**: Completed (`robot_navigation`: SLAM map + AMCL + continuous 3-leg Nav2 verified).
- **Phase 8 (Robotic Arm Manipulation using MoveIt 2)**: Completed (`robot_moveit_config`: 4-DOF KDL IK, OMPL, Gazebo trajectory execution verified).
- **Phase 9 (Object Detection and Grasping)**: Completed (`robot_perception`: OpenCV HSV + RGB-D fine alignment + physical Gazebo pick/carry/place verified).
- **Phase 10 (Complete Autonomous Workflow Integration)**: Completed (`ros2 launch robot_bringup autonomous_mission.launch.py` end-to-end mission verified in headless Gazebo).
- **Phase 11 (Final Testing and Documentation)**: Pending.
