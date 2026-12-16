# Development Roadmap

## Methodology

Every phase follows: **Plan -> Implement -> Test -> Verify -> Document**.
Each phase must be verified before starting the next phase.

## Phases

| Phase | Stage | Scope | Status |
|---|---|---|---|
| Phase 0A | Environment and Dependency Audit | Read-only audit of Ubuntu 24.04, ROS 2 Jazzy, and hardware | Completed |
| Phase 0B | Missing Dependency Installation | Install Gazebo Harmonic, Nav2, MoveIt 2, `ros2_control`, `colcon`, `rosdep` | Completed |
| Phase 0C | Functional Environment Testing | Verify ROS 2, `gz sim`, RViz2, OpenGL, `ros_gz_bridge`, `colcon` | Completed |
| Phase 1 | Project Planning and System Architecture | Finalize specs, visual concept, layout, architecture, docs, Git setup | Completed |
| Phase 2 | Robot Mechanical Design | Finalize CAD/dimensions, inertia calculations, joint limits | Completed |
| Phase 3 | URDF/Xacro Robot Description | Build modular Xacro files and verify in RViz2 | Completed |
| Phase 4 | Gazebo Simulation Environment | Create warehouse world, cargo box model, and `ros_gz` spawn | Completed |
| Phase 5 | Robot Movement and Controllers | Configure `ros2_control` and `gz_ros2_control` for base, arm, gripper | Completed |
| Phase 6 | Sensor Integration | Bridge and verify 2D LiDAR, RGB-D camera, and IMU topics | Completed |
| Phase 7 | Autonomous Navigation using Nav2 | Map warehouse with SLAM Toolbox and verify Nav2 navigation | Completed |
| Phase 8 | Robotic Arm Manipulation using MoveIt 2 | Configure MoveIt 2 SRDF, kinematics, OMPL, and trajectory execution | Completed |
| Phase 9 | Object Detection and Grasping | Implement OpenCV teal box detection, RGB-D fine base alignment (for `~0.193 m` Nav2 stopping error), and Gazebo grasping | Completed |
| Phase 10 | Complete Autonomous Workflow Integration | Build state-machine mission node and unified bringup for end-to-end execution | Completed |
| Phase 11 | Final Testing and Documentation | Full system validation, final manual simulation verification, collision monitor safety verification, metrics, and final project report | Completed |
