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

---

## Phase 3: URDF/Xacro Robot Description

| Particular | Details |
|---|---|
| Phase | Phase 3: URDF/Xacro Robot Assembly and RViz2 Verification |
| Objective | Assemble all mechanical components into `robot.urdf.xacro` and verify TF tree and RViz2 visualization |
| Implementation | Created `robot.urdf.xacro` (`base_footprint` root + 4 wheels, 4-DOF arm, 2-finger gripper, sensors), `display.launch.py`, and `rviz/robot.rviz` |
| Engineering decisions | Kept `base_footprint -> base_link` at `(0,0,0)` so all component heights reference ground `z = 0.0`; used `use_sim_time: False` for standalone RViz2 |
| Files created or updated | `ros2_ws/src/robot_description/{urdf/robot.urdf.xacro,launch/display.launch.py,rviz/robot.rviz,package.xml,CMakeLists.txt}`, `docs/{DEVELOPMENT_ROADMAP.md,DEVELOPMENT_PROGRESS.md}`, `README.md` |
| Verification | `colcon build` (`0.90s`); `check_urdf` passed; `display.launch.py` launched all 3 nodes; `tf2_echo` verified `ee_link` & `camera_depth_optical_frame`; manual RViz2 inspection (`Global Status: Ok`) & `joint_state_publisher_gui` articulation verified |
| Issues and resolutions | Initial RViz2 camera (`Distance: 1.25`) cropped upper arm; updated `robot.rviz` to `Distance: 2.5`, `Focal Point: (0.12, 0.0, 0.45)` |
| Status | Completed |
| Next step | Proceed to Phase 4 (Gazebo Simulation Environment) |

---

## Phase 4: Gazebo Simulation Environment

| Particular | Details |
|---|---|
| Phase | Phase 4: Gazebo Simulation Environment |
| Objective | Create the `8.0 x 6.0 m` warehouse world, teal cargo box model, and `ros_gz` robot spawn launch |
| Implementation | Created `robot_simulation` package with `warehouse.sdf`, `models/cargo_box/model.sdf`, `config/bridge.yaml` (`/clock`), and `launch/simulation.launch.py` |
| Engineering decisions | Kept robot description single-sourced from `robot_description/urdf/robot.urdf.xacro`; placed `cargo_box` at `(2.32, 1.50, 0.375) m` on the `0.35 m` pickup station; avoided premature controllers |
| Files created or updated | `ros2_ws/src/robot_simulation/{CMakeLists.txt,package.xml,worlds/warehouse.sdf,models/cargo_box/{model.config,model.sdf},config/bridge.yaml,launch/simulation.launch.py}`, `docs/{DEVELOPMENT_ROADMAP.md,DEVELOPMENT_PROGRESS.md}`, `README.md` |
| Verification | `colcon build` (`3.68s`); `gz sdf -k cargo_box/model.sdf` valid; `simulation.launch.py` spawned all 9 models cleanly (`autonomous_mobile_manipulator` at `(-2.49, 0.0, 0.0)`, `cargo_box` at `(2.32, 1.50, 0.375)`) and bridged `/clock`; manual Gazebo visual inspection: PASS |
| Issues and resolutions | `gz sdf -k warehouse.sdf` exited 255 because standalone `gz sdf` lacks `model://` URI callback (`gz sim` resolved `model://cargo_box` cleanly); Gazebo DART logged that `<mimic>` on `gripper_right_finger_joint` is not natively supported by physics engine (to be handled by `gz_ros2_control` in Phase 5) |
| Status | Completed |
| Next step | Proceed to Phase 5 (Robot Movement and Controllers) |

---

## Phase 5: Robot Movement and Controllers (ros2_control)

| Particular | Details |
|---|---|
| Phase | Phase 5: Robot Movement and Controllers (`ros2_control`) |
| Objective | Enable base, 4-DOF arm, and parallel gripper control in Gazebo Harmonic via `ros2_control` and `gz_ros2_control` |
| Implementation | Created `robot_control` (`controllers.yaml`, `controllers.launch.py`), `robot_description/urdf/ros2_control.xacro`, and chained controller spawners in `simulation.launch.py` |
| Engineering decisions | Replaced unsupported URDF `<mimic>` with synchronized 2-joint `JointTrajectoryController` (`gripper_controller`) for symmetrical finger control; standardized on `TwistStamped` (`use_stamped_vel: true`) |
| Files created or updated | `ros2_ws/src/robot_control/{CMakeLists.txt,package.xml,config/controllers.yaml,launch/controllers.launch.py}`, `ros2_ws/src/robot_description/urdf/{ros2_control.xacro,robot.urdf.xacro,components/gripper_geometry.xacro}`, `ros2_ws/src/robot_simulation/{package.xml,launch/simulation.launch.py}`, `docs/{SYSTEM_ARCHITECTURE.md,DEVELOPMENT_ROADMAP.md,DEVELOPMENT_PROGRESS.md}`, `README.md` |
| Verification | `colcon build` (`2.95s`); `check_urdf` passed; `odom -> base_footprint` TF active; base forward/backward/left/right/stop verified (`x: 0.0 -> 0.397 -> 0.268`, `yaw: 0.0 -> 0.792 -> 0.472`, `stop_vx: 0.0000`); arm held transport `[-0.0, -0.594, 1.387, 0.792]` & pickup `[0.198, 0.509, 1.519, -0.458]` against gravity; gripper moved symmetrically (`0.0351, 0.0351` -> `0.0125, 0.0125`); zero mimic errors |
| Issues and resolutions | Gazebo DART & `gz_ros2_control` `1.2.20` do not support URDF `<mimic>`; removed `<mimic>` and used 2-joint `JointTrajectoryController` |
| Status | Completed |
| Next step | Proceed to Phase 6 (Sensor Integration) |

---

## Phase 6: Sensor Integration

| Particular | Details |
|---|---|
| Phase | Phase 6: Sensor Integration |
| Objective | Activate 2D LiDAR, RGB-D camera, and IMU in Gazebo Harmonic and bridge to ROS 2 Jazzy |
| Implementation | Added `gz-sim-sensors-system` (`ogre2`) and `gz-sim-imu-system` to `warehouse.sdf`, Gazebo `<sensor>` blocks to `sensor_geometry.xacro`, and topic mappings to `bridge.yaml` |
| Engineering decisions | Set 2D LiDAR to `240 deg` (`±2.0944 rad`, 360 samples) to avoid rear mast occlusion; set RGB-D to `640x480` at `8 Hz` without point-cloud bridging to keep CPU `llvmpipe` load low |
| Files created or updated | `ros2_ws/src/robot_description/urdf/components/sensor_geometry.xacro`, `ros2_ws/src/robot_simulation/{worlds/warehouse.sdf,config/bridge.yaml}`, `docs/{DEVELOPMENT_ROADMAP.md,DEVELOPMENT_PROGRESS.md}`, `README.md` |
| Verification | `colcon build` (`0.69s`); `check_urdf` passed; `/scan` (`lidar_link`, `360` samples, `min=1.971 m`, `max=6.994 m`, `7.9 Hz`); `/camera/image_raw` & `/depth/image_raw` (`640x480`, `rgb8`/`32FC1`, `camera_depth_optical_frame`, `3.5-4.2 Hz`, `K[0]=554.3`); teal cargo box detected (`8538 px`, `mean_depth=0.321 m`); `/imu/data` (`imu_link`, `38.9 Hz`, `static_wz=0.0044 -> rot_max=0.6584 rad/s`) |
| Issues and resolutions | CPU `llvmpipe` renders at ~`0.5-0.8x` real-time (effective camera `3.5-4.2 Hz`, LiDAR `7.9 Hz`); acceptable for Nav2 and OpenCV perception |
| Status | Completed |
| Next step | Proceed to Phase 7 (Autonomous Navigation using Nav2) |

---

## Phase 7: Autonomous Navigation using Nav2

| Particular | Details |
|---|---|
| Phase | Phase 7: Autonomous Navigation using Nav2 |
| Objective | Map the warehouse with SLAM Toolbox and verify continuous Nav2 navigation and Shelf A obstacle avoidance |
| Implementation | Created `robot_navigation` (`mapper_params_online_async.yaml`, `nav2_params.yaml`, `navigation_goals.yaml`, `mapping.launch.py`, `navigation.launch.py`, `nav2.rviz`) and mapped `warehouse_map.{pgm,yaml}` |
| Engineering decisions | Enabled `use_composition: True` for reliable FastDDS `TRANSIENT_LOCAL` `/map` delivery to AMCL; set `enable_stamped_cmd_vel: true` across Nav2 (including `docking_server`) remapped to `/diff_drive_controller/cmd_vel`; set `x_approach = 4.33 m` (`d_park = 0.16 m`) and `inflation_radius = 0.38 m` |
| Files created or updated | `ros2_ws/src/robot_navigation/{CMakeLists.txt,package.xml,config/{mapper_params_online_async.yaml,nav2_params.yaml,navigation_goals.yaml},launch/{mapping.launch.py,navigation.launch.py},maps/warehouse_map.{pgm,yaml},rviz/nav2.rviz}`, `docs/{DEVELOPMENT_ROADMAP.md,DEVELOPMENT_PROGRESS.md}`, `README.md` |
| Verification | `colcon build` (`0.28s`); SLAM saved `185 x 133` map (`0.05 m/px`); AMCL localized `(0,0,0)`; continuous 3-leg Nav2 test `SUCCEEDED`: Home->Pickup (`err=0.193 m`, Shelf A detour `y=[1.40, 1.43]`), Pickup->Drop-off (`err=0.073 m`), Drop-off->Home (`err=0.058 m`) |
| Issues and resolutions | Non-composed Nav2 delayed `/map` delivery to AMCL and `docking_server` defaulted to unstamped `Twist`; resolved via `use_composition: True` and `docking_server.enable_stamped_cmd_vel: true`; adjusted `x_approach` to `4.33 m` and `inflation_radius` to `0.38 m`. Fixed floating `camera_mast_link` (`z = 0.30 -> 0.16 m`, `0.26 m` tall) in `sensor_geometry.xacro` so mast connects flush to chassis top |
| Status | Completed |
| Next step | Proceed to Phase 8 (Robotic Arm Manipulation using MoveIt 2) |

---

## Phase 8: Robotic Arm Manipulation using MoveIt 2

| Particular | Details |
|---|---|
| Phase | Phase 8: Robotic Arm Manipulation using MoveIt 2 |
| Objective | Integrate MoveIt 2 (`move_group`, OMPL, KDL IK) with `/arm_controller` and `/gripper_controller` for collision-free Gazebo execution |
| Implementation | Created `robot_moveit_config` (`robot.srdf`, `kinematics.yaml`, `joint_limits.yaml`, `ompl_planning.yaml`, `moveit_controllers.yaml`, `manipulation_poses.yaml`, `move_group.launch.py`, `moveit.rviz`, `scripts/station_collision_scene.py`) |
| Engineering decisions | Configured `KDLKinematicsPlugin` with `position_only_ik: true` for the 4-DOF arm; kept chassis/mast/LiDAR collision checks enabled; connected both controllers via `FollowJointTrajectory`; identified need for Phase 9 fine base alignment (`d_park ~ 0.12 m`) to compensate for Phase 7's `0.193 m` Nav2 stopping error |
| Files created or updated | `ros2_ws/src/robot_moveit_config/{CMakeLists.txt,package.xml,config/*,launch/move_group.launch.py,rviz/moveit.rviz,scripts/station_collision_scene.py}`, `docs/{DEVELOPMENT_ROADMAP.md,DEVELOPMENT_PROGRESS.md}`, `README.md` |
| Verification | `colcon build` (`1.12s`); `/compute_fk` & `/compute_ik` (`err=1`); `station_surface` (`0.60 x 0.60 x 0.35 m`) verified in `/get_planning_scene`; all arm poses (`transport`, `pre_grasp`, `grasp`, `lift`, `retreat`) executed collision-free (`err=1`); settled gripper symmetry: `open=[0.0353, 0.0371]` (`diff=1.8 mm`), `close=[0.0093, 0.0082]` (`diff=1.1 mm`) |
| Issues and resolutions | Initial test read `/joint_states` before controller settle; `0.8 s` settle confirmed `1.1–1.8 mm` finger symmetry (`0.0724 m` opening > `0.05 m` box). Phase 7 Nav2 stopping error (`~0.193 m`) can leave the box out of arm reach; Phase 9 must implement RGB-D cargo box detection, base position/orientation alignment to manipulation distance, base stop, and reachability check before grasping |
| Status | Completed |
| Next step | Proceed to Phase 9 (Object Detection and Grasping) |

---

## Phase 9: Object Detection and Grasping

| Particular | Details |
|---|---|
| Phase | Phase 9: Object Detection and Grasping |
| Objective | Implement OpenCV HSV + RGB-D 3D cargo box detection, closed-loop fine base alignment, and physical Gazebo pick-and-place |
| Implementation | Created `robot_perception` (`box_detector_node.py`, `manipulation_manager.py`, `perception_params.yaml`, `perception.launch.py`) and added Gazebo contact friction (`mu1=1.5`, `mu2=1.5`) to `gripper_geometry.xacro` |
| Engineering decisions | Closed-loop P-controller aligns `base_footprint` to `(0.45, 0.0) m` using live `/detected_box_pose` with LiDAR safety stop (`< 0.14 m`) and staleness timeout (`1.0 s`); gripper closes to `[0.008, 0.008] m` to generate real clamping force on the `0.050 m` box and verifies finger stall (`0.020..0.027 m`) after lifting |
| Files created or updated | `ros2_ws/src/robot_perception/{package.xml,setup.py,setup.cfg,config/perception_params.yaml,launch/perception.launch.py,robot_perception/{__init__.py,box_detector_node.py,manipulation_manager.py}}`, `ros2_ws/src/robot_description/urdf/components/gripper_geometry.xacro`, `docs/{DEVELOPMENT_ROADMAP.md,DEVELOPMENT_PROGRESS.md}`, `README.md` |
| Verification | `colcon build` (`1.55s`); negative detection at Home (`False`); from Phase 7's `0.193 m` Nav2 stopping pose, RGB-D fine alignment detected `(0.632, 0.177, 0.375) m`, aligned base, picked & lifted `cargo_box` (`fingers=[0.0252, 0.0247]`, `z=0.649 m`); continuously drove `2.95 m` south to Drop-off `(1.853, -1.498)` holding `cargo_box` (`z=0.649 m`); LiDAR station alignment + `place_box()` placed `cargo_box` stably on Drop-off Station at `(2.315, -1.512, 0.375) m` |
| Issues and resolutions | (1) Earlier isolated test scripts used `set_pose` before/after pick (causing apparent teleportation and dropping the un-teleported box) and open-loop driving under `< 1.0x` RTF (missing the Drop-off Station); (2) symmetric off-center grasp (`[0.0293, 0.0206]`) was rejected by per-finger bounds despite holding the box. Fixed by adding `align_to_station_lidar()`, validating total finger opening (`0.045..0.056 m`), and verifying full continuous IMU+odom transit to Drop-off without teleportation |
| Status | Completed |
| Next step | Proceed to Phase 10 (Complete Autonomous Workflow Integration and full end-to-end visual verification) |

---

## Phase 10: Complete Autonomous Workflow Integration

| Particular | Details |
|---|---|
| Phase | Phase 10: Complete Autonomous Workflow Integration |
| Objective | Integrate navigation, perception, fine alignment, manipulation, and return home into one continuous autonomous mission in Gazebo |
| Implementation | Created `robot_mission` (`mission_node.py`, `mission_params.yaml`) implementing the state machine (`INITIALIZE`, `NAVIGATE_TO_PICKUP`, `DETECT_OBJECT`, `FINE_ALIGNMENT`, `PICK_OBJECT`, `VERIFY_GRASP`, `TRANSPORT_POSE_CARRY`, `NAVIGATE_TO_DROPOFF`, `DROPOFF_ALIGNMENT`, `PLACE_OBJECT`, `VERIFY_PLACEMENT`, `TRANSPORT_POSE_RETURN`, `RETURN_HOME`, `MISSION_COMPLETE`, `SAFE_FAIL`) and `robot_bringup` (`autonomous_mission.launch.py`) |
| Engineering decisions | Reused `ManipulationManager` and Nav2 `BasicNavigator`; added LiDAR front-face perpendicular/lateral station centering (`align_perpendicular_to_station_lidar`, `center_on_station_lidar`), closed-loop odometry lateral centering (`center_laterally_on_box`), stationary settle-and-reverify in `fine_align_to_box()`, and closed-loop odometry station clearance (`backup_by_odom`) so Nav2 transitions cleanly without costmap inflation stalls |
| Files created or updated | `ros2_ws/src/robot_mission/{package.xml,setup.py,setup.cfg,resource/robot_mission,config/mission_params.yaml,robot_mission/{__init__.py,mission_node.py}}`, `ros2_ws/src/robot_bringup/{package.xml,CMakeLists.txt,launch/autonomous_mission.launch.py}`, `ros2_ws/src/robot_perception/robot_perception/manipulation_manager.py`, `ros2_ws/src/robot_navigation/config/{nav2_params.yaml,navigation_goals.yaml}`, `ros2_ws/src/robot_control/config/controllers.yaml`, `docs/{DEVELOPMENT_ROADMAP.md,DEVELOPMENT_PROGRESS.md}`, `README.md` |
| Verification | Full continuous headless Gazebo end-to-end mission (`ros2 launch robot_bringup autonomous_mission.launch.py`) completed in `4m24s` from Home `(-2.5, 0.0)` with zero resets/teleportation: navigated to Pickup, aligned `(0.445, 0.023, 0.386) m`, grasped box (`opening=0.0499 m`), navigated to Drop-off in `20.5 s`, centered on Drop-off (`front_dist=0.166 m`), placed and verified box via RGB-D at `(0.736, -0.007, 0.394) m`, and returned Home (`[-2.616, -0.036, 0.000]`); final `cargo_box` pose verified in Gazebo on Drop-off Station at `[2.320, -1.553, 0.390]` |
| Issues and resolutions | Resolved `collision_monitor` `PolygonStop` interference during close station docking, skid-steer DWB stalling/`cmd_vel_timeout` timestamp drops, diagonal grasp clipping from SLAM lateral offset, and ~7.5 cm deceleration overshoot in `fine_align_to_box()` via stationary re-verification (`0.8 s` settle) |
| Status | Completed |
| Next step | Proceed to Phase 11 (Final manual simulation verification, collision monitor safety verification, metrics, and final project report) |

---

## Phase 11: Final Testing, Code Review, Optimization and Documentation

| Particular | Details |
|---|---|
| Phase | Phase 11: Final Testing, Code Review, Optimization and Documentation |
| Objective | Audit original requirements, clean unused code/config, restore safe `collision_monitor` obstacle protection, run regression and clean-build end-to-end verification, and finalize docs |
| Code review & cleanups | Removed unused `drive_to_odom_pose()` from `manipulation_manager.py`, moved `TwistStamped` import to module top in `mission_node.py`, removed unused `auto_start` (`mission_params.yaml`) and `fine_positioning` (`perception_params.yaml`) blocks, added `nav2_msgs` dependency to `robot_mission/package.xml`, and updated `station_collision_scene.py` to upgrade from temporary `station_surface` fallback to `map`-frame `pickup_station`/`dropoff_station` cleanly |
| Safety fix | Restored `PolygonStop.enabled: True` in `nav2_params.yaml` and extended its front edge from `0.23 m` to `0.31 m` (`[[0.31, 0.23], [0.31, -0.23], [-0.23, -0.23], [-0.23, 0.23]]`, outside the LiDAR `0.16 + 0.12 = 0.28 m` blind spot); scoped `/collision_monitor/toggle` in `mission_node.py` so `PolygonStop` is disabled only during close station docking and re-enabled before every Nav2 transit and in `fail()`/`shutdown()` |
| Verification | Clean 8-package scratch `colcon build` (`7.46 s`, final `2.99 s`); `check_urdf` and `cargo_box` `gz sdf -k` passed; live `collision_monitor` obstacle-stop regression (`task-1243`) clamped `0.15 m/s` input to `[0.0, 0.0, 0.0, 0.0, 0.0]` (`cm_states=[(1, 'PolygonStop')]`), `/box_detected` at Home returned `False`, IK bounds check passed; headless end-to-end mission (`task-1250`) completed in `3m41s`. Pickup optimization cut GUI pickup time from `90-120 s` down to `55.08 s` wall (`30.18 s` sim) in full Gazebo GUI mission `task-1352` (`6m10s` ready-to-complete, `201.15 s` sim, `opening=0.0500 m`, final robot pose `[-2.556, -0.066, 0.000]`, final `cargo_box` `[2.308, -1.541, 0.390]`). Manual Gazebo GUI visual verification: PASS |
| Remaining bottlenecks & future target | Under WSL2 CPU-based GUI rendering (`~0.50-0.58x` RTF), full GUI mission takes `~6m10s` due to Nav2 `NAVIGATE_TO_PICKUP` progress-checker retries (`174 s` wall), lateral centering/drop-off alignment steps, and 1 close-range `scan=inf` fine-align retry. Target for separate Codex optimization: `<= 3 min` (`180 s`) complete GUI mission without compromising accuracy, reliability, or collision safety (Status: **Pending**) |
| Status | Completed |
| Next step | Optional separate performance optimization using Codex to achieve the `<= 3 min` GUI mission target |

## GUI mission performance follow-up

The original launch on Ubuntu 24.04 WSL2 took 63.6 s wall time (41.1 s simulation time) to reach the pickup approach after initialization. Nav2 reported a progress failure, cleared the local costmap and resumed. Pickup station alignment, detection and fine positioning then took 38.4 s wall time (25.2 s simulation time). The detector reported a 0.285 m lateral offset and fine positioning took five passes. This run stopped after placement verification failed, 228.8 s after launch.

A second run of the original code, using the OGRE GUI renderer and four llvmpipe threads, completed in 240.6 s wall time (136.4 s simulation time). The topic trace showed that the broad `cmd_vel` remap put navigation and direct docking commands on the wheel controller topic before smoothing. It also fed direct docking commands back through the smoother. Gazebo pose samples confirmed that both station approaches needed lateral correction.

The follow-up separates the navigation command topics, moves the two staging poses out of the close station approach area and uses synchronized RGB-D measurements throughout pickup. The base slows before its odometry target and the detector's acquisition timestamp is used to reject images captured before the base settles. Where LiDAR clearance permits, the robot corrects longitudinal and lateral offsets in one diagonal approach. Startup checks validate odometry, sensors, lifecycle states and the map transform while skipping duplicate lifecycle waits.

In a standard GUI run, pickup navigation took 31.2 s wall time (15.8 s simulation time) with no progress failure. Station alignment, detection and fine positioning took another 18.9 s wall time (9.5 s simulation time), with one diagonal approach and a final observed box offset within the existing 0.025 m tolerance. The mission completed in 230.4 s wall time (107.7 s simulation time). Gazebo pose samples showed the robot crossing north of Shelf A, the box held at 0.646 m during transit, the box resting on the drop-off station at `(2.329, -1.482, 0.375) m`, and the robot stopping 0.079 m from the Home spawn position.

A subsequent GUI run at 75% window scale reached drop-off but stopped during a 0.57 m diagonal approach while odometry still showed forward progress. The original 8 s elapsed timeout was too short at the measured simulation rate. Diagonal drives now use a distance-based deadline and stop sooner if odometry shows no progress for 2 s.

With the corrected timeout, OGRE for the GUI only, `LP_NUM_THREADS=4` and `QT_SCALE_FACTOR=0.75`, the mission completed in 186.9 s from launch, 178.6 s from mission initialization and 107.9 s on the Gazebo clock. The box stayed at about 0.658 m during the loaded navigation leg and came to rest on the drop-off station at `(2.339, -1.554, 0.390) m`. The robot stopped 0.099 m from the Home spawn. This run missed the 180 s launch-to-completion target by 6.9 s.

A standard GUI repeat exposed another placement verification miss despite the box resting on the station at `(2.312, -1.492, 0.390) m`. Placement verification now uses a pose captured after the base stops and can turn the camera slightly for a second view when the first view misses. It still requires RGB-D confirmation before the return leg. The first complete run with this change used OGRE for the GUI, `LP_NUM_THREADS=4` and `QT_SCALE_FACTOR=0.5`. It completed in 194.6 s wall time (114.7 s simulation time), including a 0.57 m diagonal at drop-off. The box stayed at 0.661–0.662 m during the loaded navigation leg, settled at `(2.320, -1.504, 0.390) m`, and the robot stopped 0.097 m from Home.

The repeat with the same code and GUI settings completed in **177.6 s from launch** (168.8 s from mission initialization and 105.9 s simulation time). Gazebo showed the cargo resting at `(2.374, -1.510, 0.375) m` and the robot stopped 0.074 m from Home. Both final runs bypassed Shelf A to the north, lifted and carried the cargo physically, and confirmed placement from the first stationary RGB-D view. The alternate verification view did not trigger in either completed run.

Times below are wall seconds / simulation seconds. The complete baseline used the original code and OGRE for the GUI with four llvmpipe threads. The optimized result uses the compact GUI profile in the README. Startup includes launch and initialization, and the total ends at mission completion.

| Stage | Complete baseline | Fastest final run |
|---|---:|---:|
| Startup | 30.1 / 17.1 | 18.2 / 8.6 |
| Navigate to pickup | 30.6 / 18.9 | 22.8 / 14.8 |
| Pickup alignment and detection | 31.5 / 19.5 | 11.8 / 7.4 |
| Grasp and lift | 12.5 / 6.9 | 10.8 / 6.8 |
| Fold arm and clear pickup station | 9.7 / 5.1 | 9.9 / 5.5 |
| Navigate to drop-off | 30.4 / 15.1 | 27.4 / 15.0 |
| Drop-off alignment, placement and verification | 51.7 / 27.2 | 33.4 / 20.5 |
| Return Home | 44.1 / 26.5 | 43.3 / 27.2 |
| **Total** | **240.6 / 136.4** | **177.6 / 105.9** |

The compact GUI profile met 180 s in one of the two final runs. Software rendering limited the two final runs to approximately 0.59–0.60× real time across the full launch. Loaded navigation varied from 27.4 s to 42.3 s wall time, including its Nav2 recoveries. The 180 s target has not been demonstrated consistently.

## Final GUI performance refinement

The latest saved manual GUI log ran for 200.0 s from mission-node initialization and advanced the Gazebo clock to 104.6 s. The fastest previous recorded run took 168.8 s from the same milestone and advanced the clock to 105.9 s. This timing boundary differs from the manually reported 3m06s. Loaded navigation in the manual log took 34.7 s, including three plan failures near map position `(4.0, 1.3)`, versus 27.4 s in the fastest saved run. A fresh compact software baseline completed in 167.5 s from launch (102.1 s simulation time). Its live global costmap briefly marked the drop-off approach as inscribed before the costs cleared. Nav2 recovered without altering the obstacle layers or safety checks.

On this WSLg host the default GLX renderer was llvmpipe, while Mesa D3D12 detected the Intel Iris Xe GPU. Applying D3D12 to the entire Gazebo process pair slowed the simulation during pickup, so that trial was stopped. The opt-in `wsl_gpu_gui:=true` launch runs the full-size Gazebo window with D3D12 and OGRE, and keeps the existing OGRE2 sensor renderer on llvmpipe. Process mappings confirmed that only the GUI loaded D3D12. The split-rendering experiment completed in 171.8 s from launch (110.1 s simulation time).

One launch-flag trial stopped when MoveIt rejected the gripper's starting position at its travel bound during placement. The release request now retries once after fresh feedback when MoveIt rejects the start state before motion. It still uses the same MoveIt planning and bounds checks, and returns failure if the retry is rejected. An isolated check covered retry success, a second rejection, and the absence of retries after a controller failure.

Both serial verification runs used the final code and the full-size GUI with `wsl_gpu_gui:=true`.

| Run | Launch to completion | Mission-node elapsed | Gazebo time at completion | Load transit | Home distance from spawn |
|---|---:|---:|---:|---:|---:|
| 1 | 168.4 s | 161.1 s | 106.9 s | 26.5 s | 0.077 m |
| 2 | 169.1 s | 161.4 s | 108.5 s | 24.5 s | 0.102 m |

Gazebo pose samples showed both runs bypassing Shelf A, carrying the cargo above the floor and leaving it on the drop-off station at `(2.362, -1.508, 0.375) m` and `(2.305, -1.514, 0.390) m`, respectively. The gripper opening after lift was 0.0499 m in both runs. Each run recovered from two transient global planner failures and confirmed placement on its first camera view. Neither run needed the release retry. The full-size D3D12 profile averaged about 0.64× real time over these launches and completed both under 180 s on the tested host.


## Approved Final Manual Verification

The final manual demonstration completed the autonomous pickup, transport, placement, and return to Home in **2 min 23 s**. The preceding manual optimization milestone was **3 min 6 s**. Compared with the original **6 min 10 s**, the approved demonstration saved **3 min 47 s**, a **61.35%** reduction. This is the approved manual baseline. The instrumented runs above retain their original timing boundaries and results.

## Startup reliability follow-up

After a WSL restart, a GUI launch opened Gazebo but the mission coordinator exited because it did not observe MoveIt `/move_action` readiness. Nav2 managed nodes were active. The wheel controller also reported old velocity commands exceeding its 1.0 s command timeout.

Review showed startup readiness checks were not servicing the mission node's ROS callbacks while waiting for services and actions. Sensor readiness also checked for a `/clock` publisher rather than observing advancing simulation time. This could leave readiness data stale during startup. The original report's exact transient cause of the unavailable MoveIt action was not independently reproduced in a clean launch, so the correction addresses the confirmed readiness mechanism without claiming a more specific DDS failure. The old wheel-command warnings were secondary: the stop routine reused one timestamp for repeated zero commands, and the controller correctly rejected a stale command under its existing watchdog.

The startup correction uses callback-spinning readiness checks with monotonic deadlines, checks for a nonzero simulation clock, and handles a missing planning-scene response as a bounded startup failure. Repeated stop commands now receive current simulation timestamps. In the `wsl_gpu_gui:=true` profile, ROS launch owns the Gazebo server process directly; this prevents the shell-launched server from remaining alive after launch shutdown and interfering with a subsequent start. Navigation, sensors, robot model, physics, and GPU rendering configuration were not changed.

After the correction, two serial fresh-shell GUI runs completed from launch in **162.3 s** and **174.5 s**. Both started the mission automatically, completed pickup, physical transport, placement, and return to Home, and remained within the 180 s target. The Gazebo server exited with its launch process on shutdown. A subsequent manual verification by the project owner confirmed that the fresh launch and complete autonomous simulation work correctly. No duration was supplied for that manual run, so these instrumented measurements are not presented as manual timings. The project owner's approved **2 min 23 s manual performance baseline** remains unchanged; the startup follow-up does not replace it.

The successful fresh-shell runs establish relaunch behavior in separate terminal environments. A full WSL restart was not repeated as part of this follow-up. The measured durations are host-specific observations, not a guarantee for every launch.

## Gazebo Transport discovery follow-up

A later GUI launch showed a black scene while `ros_gz_sim create` repeatedly waited for `/world/warehouse/create`. Nav2 logged missing `odom` transforms because the robot had not spawned and wheel odometry was unavailable. Gazebo logs showed that the warehouse and create service had initialized, but the GUI and spawner could not discover the server. Two orphaned Gazebo processes were found and stopped. A server-only comparison reproduced discovery failure with the default interface and with a new partition. Setting `GZ_IP=127.0.0.1` made world discovery and the create service available. The precise WSL networking change that triggered this remains unknown.

The WSL GPU GUI launch now binds Gazebo Transport to loopback and sets a unique partition per launch. Robot spawning has a 30-second deadline, and controllers start only after successful entity creation. Gazebo exit handling avoids repeated shutdown requests. The standard launch path, rendering setup, robot, warehouse, sensors, navigation, manipulation, and mission workflow were not changed.

Three fresh-shell GUI launches spawned the robot and reached mission readiness in 15.4 to 17.0 seconds. Two completed the full workflow, including physical grasp, verified placement, and return Home, in 153.3 and 151.2 seconds. Both finished under 180 seconds. The second run started successfully but failed grasp verification after asymmetric finger feedback, then exhausted three detection attempts. It is recorded as an unsuccessful grasping run. The approved manual baseline remains **2 min 23 s**.

Gazebo GUI and server processes exited without orphan processes. A later full mission completed successfully, though the server needed forced termination during teardown alongside crashing MoveIt and Nav2 nodes. An isolated shutdown check after adding the shutdown guard also exited without orphan Gazebo processes, while ROS launch still returned nonzero during other node teardown. The tests were repeated in the current WSL session. WSL was not rebooted during this follow-up.
