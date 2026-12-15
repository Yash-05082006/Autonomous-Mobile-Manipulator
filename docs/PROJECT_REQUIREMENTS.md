# Project Requirements

## 1. Course Information

| Field | Details |
|---|---|
| University | Vijaybhoomi University |
| School | Vijaybhoomi School of Science and Technology |
| Course | IoT & Robotics (`STET302`) |
| Assessment | End Term Project (CO4, 40 Marks) |
| Project Title | Design and Simulation of an Autonomous Mobile Manipulator Using ROS 2 |

## 2. Functional Objectives

The autonomous mobile manipulator must execute the following workflow in simulation without continuous manual control:

1. Navigate autonomously inside an indoor environment.
2. Detect and locate a target object using onboard sensors.
3. Approach the object while avoiding obstacles.
4. Pick up the object using the robotic arm and gripper.
5. Transport the object to a designated drop-off station.
6. Place and release the object cleanly.
7. Return automatically to its initial home position.

## 3. Mandatory Technical Specifications

| Component | Mandatory Requirement | Planned Implementation |
|---|---|---|
| Mobile Base | Differential drive or steering | 4-wheel differential / skid-steer drive |
| Drive Wheels | 4 wheels | 4 driven wheels (`0.06 m` radius) |
| Robotic Arm | 3 to 4 revolute joints | 4 revolute joints (waist yaw, shoulder, elbow, wrist pitch) |
| End Effector | Two-finger parallel gripper | Two-finger parallel gripper (prismatic fingers) |
| Sensors | 2D LiDAR, RGB-D camera, IMU | Top-mounted 2D LiDAR, front RGB-D camera, chassis IMU |
| Simulation | Gazebo Harmonic | Gazebo Harmonic (`8.15.0`) via `ros_gz` |
| Middleware | ROS 2 Jazzy | ROS 2 Jazzy (`Ubuntu 24.04 Noble`) |
| Robot Description | URDF/Xacro | Custom modular Xacro/URDF |
| Manipulation | MoveIt 2 | MoveIt 2 (`OMPL` + `ros2_control`) |
| Navigation | Nav2 | Nav2 + SLAM Toolbox |

## 4. Design Restrictions

- Students must design their own mobile chassis and mounting structures.
- Existing models may be reused only for individual parts (wheels, sensors, grippers).
- A complete prebuilt robot must not replace the custom robot design.
- Physical grasping in Gazebo must hold the object without teleportation or fake attachment.
- Target object location must be detected from sensor data, not hardcoded.
