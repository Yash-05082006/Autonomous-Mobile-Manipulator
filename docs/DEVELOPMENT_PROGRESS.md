# Development Progress Log

## Phase 0 (0A, 0B, 0C): Environment Setup and Verification

| Particular | Details |
|---|---|
| Phase | Phase 0A, 0B, and 0C: Environment Audit, Installation, and Functional Testing |
| Objective | Establish and verify a working ROS 2 Jazzy + Gazebo Harmonic environment on Ubuntu 24.04 WSL2 |
| Implementation | Audited system; installed `colcon`, `rosdep`, `mesa-utils`, `liburdfdom-tools`, `ros-jazzy-ros-gz`, `ros2_control`, `ros2_controllers`, `gz_ros2_control`, `xacro`, `joint_state_publisher`, `Nav2`, `slam_toolbox`, and `MoveIt 2`; initialized `rosdep` |
| Engineering decisions | Retained Fast DDS (`rmw_fastrtps_cpp`), used ROS vendor Gazebo Harmonic (`8.15.0`), kept `/home/yash06/ros2_ws/` isolated |
| Files created or updated | None in project directory (system packages and `/etc/ros/rosdep/sources.list.d/20-default.list` only) |
| Verification | Verified `ROS_DISTRO=jazzy`, talker/listener, `glxinfo -B` (Mesa `llvmpipe` OpenGL 4.5), `gz sim` `8.15.0` `/clock`, `ros_gz_bridge`, `rviz2`, temp `colcon build`, Python imports (`rclpy`, `cv2`, `numpy`, `cv_bridge`), `dpkg --audit`, and `sudo apt-get check` |
| Issues and resolutions | WSLg uses CPU software rendering (`llvmpipe`); mitigated by planning lightweight meshes and `colcon --parallel-workers 2` |
| Status | Completed |
| Next step | Complete Phase 1 architecture review and approval |

---

## Phase 1: Project Planning and System Architecture

| Particular | Details |
|---|---|
| Phase | Phase 1: Project Planning and System Architecture |
| Objective | Finalize mechanical specs, target cargo box, warehouse layout, ROS 2 architecture, docs, and Git foundation |
| Implementation | Created `.gitignore`, `ros2_ws/src/.gitkeep`, `README.md`, and `docs/` files; initialized Git on `main` with `origin` remote |
| Engineering decisions | 4-DOF arm (`0.22/0.20/0.10 m`), `d_park = 0.12 m`; `0.48 x 0.46 m` Nav2 footprint; camera at `(0.12, 0.0, 0.42) m` `-12 deg`; `GripperActionController` (`GripperCommand`); `SAFE_FAIL` with max 2 retries |
| Files created or updated | `.gitignore`, `README.md`, `ros2_ws/src/.gitkeep`, `docs/PROJECT_REQUIREMENTS.md`, `docs/ROBOT_DESIGN.md`, `docs/SYSTEM_ARCHITECTURE.md`, `docs/DEVELOPMENT_ROADMAP.md`, `docs/DEVELOPMENT_PROGRESS.md` |
| Verification | Verified `.gitignore` excludes `reference/` and `ros2_ws/{build,install,log}/`; verified Git `main` branch and remote URL |
| Issues and resolutions | None |
| Status | Completed |
| Next step | Proceed to Phase 2 (Robot Mechanical Design) |

---

## Phase 2: Robot Mechanical Design

| Particular | Details |
|---|---|
| Phase | Phase 2: Robot Mechanical Design |
| Objective | Implement reusable, dimensionally consistent Xacro mechanical component definitions in `robot_description` |
| Implementation | Created `robot_description` package with single-source-of-truth dimensions, inertial macros, industrial materials, and modular base, 4-wheel, 4-DOF arm, 2-finger gripper, and sensor Xacro macros |
| Engineering decisions | Offset RGB-D camera laterally to `y = 0.08 m` (`(0.12, 0.08, 0.42) m`) to clear the `upper_arm_link` forward pitch sweep while keeping `z = 0.42 m` and `-12 deg` pitch |
| Files created or updated | `ros2_ws/src/robot_description/{CMakeLists.txt,package.xml,urdf/mechanical_dimensions.xacro,urdf/components/{base,arm,gripper,sensor}_geometry.xacro}`, `docs/{ROBOT_DESIGN.md,DEVELOPMENT_ROADMAP.md,DEVELOPMENT_PROGRESS.md}` |
| Verification | `colcon build --packages-select robot_description` succeeded (`2.27s`); temporary Xacro expansion passed `check_urdf`; verified 17 inertial links (`9.27 kg` total, all inertias > 0) and wrist target distance `0.272 m <= 0.420 m` |
| Issues and resolutions | Camera mast at `y = 0.0` intersected `upper_arm_link` forward pitch; resolved by offsetting camera/mast to `y = 0.08 m` |
| Status | Completed |
| Next step | Proceed to Phase 3 (URDF/Xacro Robot Description assembly and RViz2 preview) |
