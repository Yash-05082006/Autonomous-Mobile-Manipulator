# System Architecture

## 1. High-Level Architecture

```mermaid
flowchart LR
    GZ["Gazebo Harmonic 8.15.0\n(Physics, Sensors, Cargo Box)"]
    BRIDGE["ros_gz_bridge\n(/clock, /scan, /camera, /imu)"]
    CTRL["ros2_control + gz_ros2_control\n(diff_drive, arm, gripper)"]
    NAV["Nav2 + SLAM Toolbox / AMCL"]
    MOVEIT["MoveIt 2 (move_group + OMPL)"]
    PERC["robot_perception\n(OpenCV HSV + RGB-D 3D Pose)"]
    MISSION["robot_mission\n(State Machine Coordinator)"]
    RVIZ["RViz2 Visualization"]

    GZ <--> BRIDGE
    GZ <--> CTRL
    BRIDGE --> NAV
    BRIDGE --> PERC
    CTRL --> NAV
    CTRL <--> MOVEIT
    PERC --> MISSION
    NAV <--> MISSION
    MOVEIT <--> MISSION
    NAV --> RVIZ
    MOVEIT --> RVIZ
```

## 2. ROS 2 Package Structure

| Package | Build Type | Responsibility | Main Dependencies | Phase |
|---|---|---|---|---|
| `robot_description` | `ament_cmake` | Xacro/URDF, inertia, sensors, `ros2_control` tags | `xacro`, `urdf`, `robot_state_publisher` | Phase 3 |
| `robot_simulation` | `ament_cmake` | Warehouse world, cargo box SDF, `ros_gz` bridge & spawn | `ros_gz_sim`, `ros_gz_bridge`, `ros_gz_image` | Phase 4 |
| `robot_control` | `ament_cmake` | Base, arm, and gripper controller YAML and launch | `ros2_control`, `ros2_controllers`, `gz_ros2_control` | Phase 5 |
| `robot_bringup` | `ament_cmake` | Central launch coordination across subsystems | `robot_simulation`, `robot_navigation`, `robot_moveit_config`, `robot_perception`, `robot_mission` | Phase 10 |
| `robot_navigation` | `ament_cmake` | SLAM Toolbox config, saved map, Nav2 parameters | `navigation2`, `nav2_bringup`, `slam_toolbox` | Phase 7 |
| `robot_moveit_config` | `ament_cmake` | SRDF, kinematics, OMPL, MoveIt controller mapping | `moveit`, `moveit_planners_ompl`, `moveit_kinematics` | Phase 8 |
| `robot_perception` | `ament_python` | OpenCV HSV teal box detection + RGB-D 3D pose | `rclpy`, `cv_bridge`, `sensor_msgs`, `tf2_ros` | Phase 9 |
| `robot_mission` | `ament_python` | Autonomous state-machine mission coordinator | `rclpy`, `nav2_simple_commander`, `moveit_msgs` | Phase 10 |

## 3. Coordinate Frames (TF Tree)

```mermaid
flowchart TD
    map["map (slam_toolbox / nav2_amcl)"] --> odom["odom (diff_drive_controller)"]
    odom --> base_footprint["base_footprint"]
    base_footprint --> base_link["base_link (static, robot_state_publisher)"]
    base_link --> wheels["front/rear_left/right_wheel_link (continuous)"]
    base_link --> lidar["lidar_link (static)"]
    base_link --> imu["imu_link (static)"]
    base_link --> cam["camera_link -> camera_depth_optical_frame (static)"]
    base_link --> mount["arm_mount_link (static)"]
    mount --> j1["arm_base_link (J1 yaw)"]
    j1 --> j2["upper_arm_link (J2 shoulder)"]
    j2 --> j3["forearm_link (J3 elbow)"]
    j3 --> j4["wrist_link (J4 wrist)"]
    j4 --> gripper["gripper_base_link -> left/right_finger_link + ee_link"]
```

- **Dynamic Transforms**: `map -> odom` (SLAM Toolbox / AMCL), `odom -> base_footprint` (`diff_drive_controller`), and `joint_states -> TF` (`robot_state_publisher`).
- **Static Transforms**: Chassis-to-sensor, chassis-to-arm-mount, and `camera_link -> camera_depth_optical_frame` published once by `robot_state_publisher`.

## 4. Essential Communication Interfaces (ROS 2 Jazzy)

| Interface | Message / Action Type | Publisher / Server | Subscriber / Client | Purpose |
|---|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | `ros_gz_bridge` | All nodes (`use_sim_time: true`) | Synchronized simulation time |
| `/joint_states` | `sensor_msgs/msg/JointState` | `joint_state_broadcaster` | `robot_state_publisher`, `move_group` | Arm, wheel, and gripper state |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | `robot_state_publisher`, Nav2, `diff_drive` | Nav2, MoveIt 2, Perception, RViz2 | Coordinate transforms |
| `/diff_drive_controller/cmd_vel` | `geometry_msgs/msg/TwistStamped` | Nav2 `controller_server` (`enable_stamped_cmd_vel: true`) | `diff_drive_controller` | Mobile base velocity commands |
| `/diff_drive_controller/odom` | `nav_msgs/msg/Odometry` | `diff_drive_controller` | Nav2 | Wheel odometry |
| `/scan` | `sensor_msgs/msg/LaserScan` | `ros_gz_bridge` | SLAM Toolbox, AMCL, Nav2 costmaps | 2D LiDAR obstacle & map data |
| `/camera/image_raw`, `/camera/depth/image_raw`, `/camera/camera_info` | `sensor_msgs/msg/Image`, `CameraInfo` | `ros_gz_bridge` / `ros_gz_image` | `robot_perception` | RGB-D target box detection |
| `/imu/data` | `sensor_msgs/msg/Imu` | `imu_sensor_broadcaster` | Diagnostics / EKF (if needed) | Base orientation & angular rate |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | `bt_navigator` | `robot_mission` | Autonomous navigation goals |
| `/detected_box_pose` | `geometry_msgs/msg/PoseStamped` | `robot_perception` | `robot_mission` | 3D target pose in `base_footprint` |
| `/collision_monitor/toggle` | `nav2_msgs/srv/Toggle` | `collision_monitor` | `robot_mission` | Disable `PolygonStop` only during close station docking |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | `joint_trajectory_controller` | MoveIt 2 `move_group` | 4-DOF arm trajectory execution |
| `/gripper_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | `joint_trajectory_controller/JointTrajectoryController` | MoveIt 2 (`FollowJointTrajectory`) / `robot_mission` | Synchronized dual-finger parallel gripper (`0.0` to `0.04 m` per finger) |

## 5. Navigation, Perception, and Manipulation Strategy

- **Navigation**: Offline SLAM Toolbox map in Phase 7, then `nav2_map_server` + `nav2_amcl` + Nav2 using polygonal footprint `0.48 x 0.46 m` (`[[0.24, 0.23], [0.24, -0.23], [-0.24, -0.23], [-0.24, 0.23]]`, circumscribed radius `0.332 m`) and `collision_monitor` `PolygonStop` (`[[0.31, 0.23], [0.31, -0.23], [-0.23, -0.23], [-0.23, 0.23]]`, toggled off only during close station docking).
- **Perception**: OpenCV HSV segmentation tuned on simulated RGB images (no ML/OCR), largest-contour centroid, depth lookup from 1:1 aligned depth image (`camera_depth_optical_frame`, `+Z` forward, `+X` right, `+Y` down) + `camera_info`, transformed to `base_footprint` via `tf2_ros`.
- **Manipulation & Grasp Verification**: MoveIt 2 `arm` group (4-DOF IK) + `joint_trajectory_controller/JointTrajectoryController` (`control_msgs/action/FollowJointTrajectory` on `/gripper_controller/follow_joint_trajectory`, commanding both `gripper_left_finger_joint` and `gripper_right_finger_joint` symmetrically from `0.0` to `0.04 m`, `0.0` to `0.08 m` total opening). Mobile base remains stopped during manipulation. Real Gazebo friction (`mu = 1.5` fingers, `1.2` box) holds the box; grasp verification confirms finger stall around `0.045..0.056 m` total opening after lifting before attaching in MoveIt planning scene.

## 6. Autonomous Mission Flowchart

```mermaid
flowchart TD
    S0([Initialize]) --> S1[Navigate to Pickup Area]
    S1 -->|Arrived| S2[Stop Base & Detect Teal Box]
    S1 -->|Nav Fail, retry <= 2| S1
    S1 -->|Retries Exhausted| FAIL([SAFE_FAIL: Stop Base & Abort])

    S2 -->|Found| S3[Approach Target]
    S2 -->|Not Found, retry <= 2| S2
    S2 -->|Retries Exhausted| FAIL

    S3 -->|Aligned| S4[Stop Base & Plan/Execute Grasp]
    S3 -->|Approach Fail, retry <= 2| S2
    S3 -->|Retries Exhausted| FAIL

    S4 -->|Closed & Lifted| S5{Verify Pickup}
    S4 -->|Plan/Grasp Fail, retry <= 2| S2
    S4 -->|Retries Exhausted| FAIL

    S5 -->|Box Held| S6[Move Arm to Transport Pose]
    S5 -->|Empty / Slipped, retry <= 2| S2
    S5 -->|Retries Exhausted| FAIL

    S6 --> S7[Navigate to Drop-off Station]
    S7 -->|Dropped Box| FAIL
    S7 -->|Nav Fail, retry <= 2| S7
    S7 -->|Retries Exhausted| FAIL
    S7 -->|Arrived| S8[Stop Base & Place/Release Box]

    S8 -->|Place Fail, retry <= 2| S8
    S8 -->|Retries Exhausted| FAIL
    S8 -->|Released| S9[Move Arm to Transport Pose]

    S9 --> S10[Return to Home Pose]
    S10 -->|Nav Fail, retry <= 2| S10
    S10 -->|Retries Exhausted| FAIL
    S10 -->|Arrived Home| S11([Mission Completed])
```
