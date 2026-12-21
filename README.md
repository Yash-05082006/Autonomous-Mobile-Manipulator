# Autonomous Mobile Manipulator Using ROS 2

A custom mobile robot that retrieves a cargo box in a simulated indoor warehouse and delivers it without continuous manual control. The robot navigates around shelving, locates and grasps the box using onboard sensors, places it on a designated station, and returns to Home.

Developed for IoT & Robotics (STET302, CO4) at Vijaybhoomi School of Science and Technology. The complete mission was manually verified in Gazebo. The approved final demonstration took **2 min 23 s**, saving **3 min 47 s (61.35%)** compared with the original implementation.

## Achieved Requirements

| Requirement | Implementation |
|---|---|
| Indoor navigation and obstacle avoidance | Nav2 plans around warehouse shelving using a saved SLAM Toolbox map, AMCL localization, LiDAR costmaps, and collision monitoring during transit. |
| Sensor based target detection and approach | OpenCV identifies the teal cargo box. Matched RGB and depth images provide its 3D position, and RGB-D, LiDAR, and wheel odometry guide the final approach. |
| Physical pickup and transport | MoveIt 2 plans motions for the four joint arm and synchronized parallel gripper. Gazebo contact and friction hold the cargo during transport. |
| Placement and return | The robot aligns to the drop-off station, releases the box, confirms placement with RGB-D, and navigates back to Home. |
| Custom robot and required sensors | The Xacro model defines a custom chassis and mounts, four driven wheels, four revolute arm joints, a two-finger gripper, 2D LiDAR, an RGB-D camera, and an IMU. |

MoveIt models the carried box in its planning scene for collision checking. The box stays a physical Gazebo object throughout the mission. See the [original project requirements](docs/PROJECT_REQUIREMENTS.md).

## Robot and Warehouse

The four-wheel differential drive chassis measures 0.42 × 0.32 × 0.12 m. The arm has waist yaw, shoulder pitch, elbow pitch, and wrist pitch, with a parallel gripper at the end. The camera is mounted off the arm centerline to clear the arm's sweep. The front LiDAR provides a 240° scan.

The 8 × 6 m warehouse has two shelving obstacles and two stations with 0.35 m surfaces. In Gazebo world coordinates, Home is at `(-2.5, 0.0)` m, Pickup at `(2.5, 1.5)` m, and Drop-off at `(2.5, -1.5)` m. The teal cargo box is 0.08 × 0.05 × 0.05 m. These station locations define the environment and navigation goals. The pickup pose comes from live RGB-D data.

![Warehouse layout showing Home, shelving, and the two stations](docs/diagrams/warehouse_layout.svg)

[Robot and cargo box concepts](docs/ROBOT_DESIGN.md) · [Robot diagram](docs/diagrams/robot_concept.svg) · [Cargo box diagram](docs/diagrams/cargo_box_concept.svg)

## Technology Stack

| Layer | Tools |
|---|---|
| Platform and simulation | Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, `ros_gz_sim`, `ros_gz_bridge` |
| Description and control | URDF/Xacro, `ros2_control`, `gz_ros2_control` |
| Navigation | Nav2, AMCL, SLAM Toolbox, Nav2 Collision Monitor |
| Manipulation | MoveIt 2, OMPL, KDL, joint trajectory controllers |
| Perception and orchestration | Python, `rclpy`, OpenCV, NumPy, `cv_bridge`, TF2 |
| Visualization | Gazebo GUI and optional RViz2 |

## System Architecture

```mermaid
flowchart LR
    GZ["Gazebo Harmonic: warehouse, robot, sensors"]
    Bridge["ROS bridge: clock, scan, RGB-D, IMU"]
    Model["Xacro and robot_state_publisher"]
    Map["Saved SLAM Toolbox map"]
    Nav["Nav2 and AMCL"]
    Guard["Velocity smoother and Collision Monitor"]
    Vision["RGB-D cargo detector"]
    Mission["Mission coordinator"]
    MoveIt["MoveIt 2"]
    Control["ros2_control: base, arm, gripper"]
    GZ --> Bridge
    GZ <--> Control
    Control -->|"Joint states"| Model
    Model -->|"TF"| Nav
    Model -->|"TF"| Vision
    Map --> Nav
    Bridge --> Nav
    Bridge --> Vision
    Bridge -->|"Sensor readiness"| Mission
    Vision -->|"Detected box pose"| Mission
    Mission -->|"Navigation goals"| Nav
    Nav --> Guard -->|"Transit velocity"| Control
    Control -->|"Wheel odometry"| Nav
    Control -->|"Odometry and joint feedback"| Mission
    Bridge -->|"LiDAR for docking"| Mission
    Mission -->|"Close docking velocity"| Control
    Mission -->|"Arm and gripper goals"| MoveIt
    MoveIt -->|"Joint trajectories"| Control
```

Nav2 handles transit between stations. The mission coordinator takes over at close range for LiDAR and RGB-D docking. The collision monitor is restored before Nav2 transit resumes. See [System Architecture](docs/SYSTEM_ARCHITECTURE.md) for ROS interfaces and coordinate frames.

## Autonomous Mission

```mermaid
flowchart TD
    Start["Initialize sensors, controllers, Nav2 and MoveIt"] --> Pickup["Navigate to pickup around shelving"]
    Pickup --> Detect["Detect the box and refine the base position"]
    Detect --> Pick["Grasp, lift, verify the grip and fold the arm"]
    Pick --> Carry["Back clear and navigate to drop-off"]
    Carry --> Align["Center and align with LiDAR"]
    Align --> Place["Place and release the box, fold the arm and back away"]
    Place --> Verify["Confirm placement with a fresh RGB-D view"]
    Verify --> Home["Navigate to Home and stop"]
    Home --> Done["Mission complete"]
    Detect -. "Unrecoverable fault or exhausted retries" .-> Fail["Stop the base and report failure"]
    Carry -. "Unrecoverable fault or exhausted retries" .-> Fail
    Verify -. "Placement cannot be confirmed" .-> Fail
```

## Simulation Demonstration

The screenshots below show the mission stages in chronological order.

<table>
  <tr>
    <td align="center"><strong>Initial Home Position</strong><br>The robot initializes at its designated home position.<br><img src="docs/screenshots/01-home-position.png" width="400" alt="Robot at its designated home position in the warehouse"></td>
    <td align="center"><strong>Object Detection and Pickup</strong><br>The robot detects, aligns with and grasps the cargo box.<br><img src="docs/screenshots/02-object-pickup.png" width="400" alt="Robot arm grasping the cargo box at pickup"></td>
  </tr>
  <tr>
    <td align="center"><strong>Cargo Transportation</strong><br>The robot transports the cargo box towards the drop-off station.<br><img src="docs/screenshots/03-cargo-transport.png" width="400" alt="Robot transporting the cargo box through the warehouse"></td>
    <td align="center"><strong>Object Placement</strong><br>The robot places the cargo box at the designated drop-off station.<br><img src="docs/screenshots/04-object-placement.png" width="400" alt="Robot placing the cargo box on the drop-off station"></td>
  </tr>
  <tr>
    <td align="center"><strong>Return Navigation</strong><br>The robot navigates back towards Home while avoiding obstacles.<br><img src="docs/screenshots/05-return-navigation.png" width="400" alt="Robot navigating around warehouse obstacles toward Home"></td>
    <td align="center"><strong>Mission Completion</strong><br>The robot successfully returns to its home position.<br><img src="docs/screenshots/06-mission-complete.png" width="400" alt="Robot returned to its home position after completing the mission"></td>
  </tr>
</table>

## Repository Layout

```text
.
├── README.md
├── docs/
│   ├── diagrams/
│   ├── PROJECT_REQUIREMENTS.md
│   ├── ROBOT_DESIGN.md
│   ├── SYSTEM_ARCHITECTURE.md
│   ├── DEVELOPMENT_ROADMAP.md
│   └── DEVELOPMENT_PROGRESS.md
└── ros2_ws/
    └── src/
        ├── robot_bringup/
        ├── robot_control/
        ├── robot_description/
        ├── robot_mission/
        ├── robot_moveit_config/
        ├── robot_navigation/
        ├── robot_perception/
        └── robot_simulation/
```

| ROS 2 package | Responsibility |
|---|---|
| `robot_bringup` | Launches Gazebo, navigation, MoveIt, perception, and the autonomous mission. |
| `robot_control` | Configures and starts the wheel, arm, gripper, and joint state controllers. |
| `robot_description` | Defines custom robot geometry, inertia, joints, sensors, and simulated control interfaces. |
| `robot_mission` | Coordinates navigation, detection, preparation for grasping, pickup, transport, placement, verification, and return. |
| `robot_moveit_config` | Defines planning groups, kinematics, joint limits, controller interfaces, and station collision geometry. |
| `robot_navigation` | Provides SLAM Toolbox settings, the warehouse map, Nav2 and AMCL configuration, and station approach goals. |
| `robot_perception` | Detects the cargo box and provides fine positioning and manipulation routines. |
| `robot_simulation` | Defines the warehouse and cargo models, Gazebo launch, and ROS bridge configuration. |

## Completed Development Phases

| Phase | Completed work |
|---|---|
| 0A | Audited the Ubuntu, WSL2, and ROS 2 environment. |
| 0B | Installed simulation, navigation, control, planning, and build dependencies. |
| 0C | Checked ROS communication, Gazebo, RViz2, the bridge, and build tools. |
| 1 | Defined requirements, architecture, and warehouse layout. |
| 2 | Designed the chassis, mounts, arm, gripper, and wheel geometry. |
| 3 | Assembled the modular Xacro model and inspected the robot in RViz2. |
| 4 | Built the Gazebo warehouse, stations, and cargo model. |
| 5 | Integrated and verified base, arm, and gripper control. |
| 6 | Integrated and checked LiDAR, RGB-D, and IMU topics. |
| 7 | Created the warehouse map and verified Nav2 navigation and obstacle avoidance. |
| 8 | Integrated MoveIt planning and trajectory execution. |
| 9 | Verified RGB-D detection, fine alignment, and physical grasping. |
| 10 | Connected all subsystems into the autonomous mission. |
| 11 | Verified the complete workflow, collision monitor behavior, and performance. |

The [development roadmap](docs/DEVELOPMENT_ROADMAP.md) and [progress log](docs/DEVELOPMENT_PROGRESS.md) preserve the phase records and benchmark details.

## Challenges and Solutions

| Challenge | Root cause and implemented solution |
|---|---|
| Gripper mimic error | The Gazebo DART and simulated control configuration did not support the original mimic joint. A two-joint trajectory controller now commands both fingers together. |
| Camera mast mounting | The centered mast intersected the arm sweep, and its initial base mount sat above the chassis. The camera and mast were moved laterally, and the mast was anchored to the chassis top. |
| Navigation recoveries | The early pickup approach sat close to the station's inflated costmap and could trigger the progress checker. Revised staging poses leave room for sensor-guided docking. Nav2 still recovers from transient costmap or planning failures. |
| Fine alignment delays | Sequential turns and corrections took time, and coasting could invalidate an alignment measurement. The robot uses a clearance-checked diagonal when feasible, slows near its odometry target, and confirms alignment after stopping. |
| Sensor callback delays and stale detections | The detector could combine RGB with a depth image from a different instant. It now pairs images by acquisition timestamp, skips depth conversion when there is no qualifying contour, and retains the sensor timestamp for fresh-frame checks. Mission readiness uses detector status in place of duplicate image subscriptions. |
| Velocity command routing | A broad remap sent navigation velocities to the wheel controller before filtering and fed docking commands back through the smoother. Separate topics now route Nav2 commands through smoothing and collision monitoring before the wheel controller. |
| Gazebo rendering bottleneck | The WSL2 software renderer slowed elapsed time even when simulation time changed little. The optimized launch uses Mesa D3D12 for the full-size GUI and keeps the sensor renderer on llvmpipe. Physics and sensor settings are retained. |
| Startup readiness and shutdown | Startup service checks could wait without servicing ROS callbacks, delaying discovery while simulation time was not advancing. Readiness now spins callbacks against bounded monotonic deadlines and requires a nonzero simulation clock. Repeated base stop commands receive fresh simulation timestamps. In the WSL GPU GUI profile, Gazebo server is launched as a process owned by ROS launch so shutdown also stops the server. |
| Gazebo Transport discovery on WSL | The Gazebo server initialized the warehouse, but GUI and spawner service discovery could not find it on the WSL network interfaces. The WSL GPU GUI profile now binds Gazebo Transport to loopback and gives each launch a unique partition. Robot spawning has a bounded deadline, and controllers start only after successful creation. |

## Performance and Verification

| Manual milestone | Elapsed time |
|---|---:|
| Original implementation | 6 min 10 s |
| First major optimization | 3 min 6 s |
| **Final approved manual baseline** | **2 min 23 s** |
| **Time saved against the original** | **3 min 47 s (61.35%)** |

**Manual verification.** The final demonstration completed indoor obstacle avoidance, sensor-based detection and approach, physical pickup and transport, placement, and return to Home. The 2 min 23 s result is the approved observation for that demonstration. Elapsed time varies by host, rendering load, and navigation recoveries.

**Automated observation runs.** Two separate, instrumented full-size GUI runs finished in **168.4 s** and **169.1 s** from launch. Gazebo pose samples showed the robot passing north of Shelf A, carrying the box, leaving it on the drop-off station, and stopping within **7.7 cm** and **10.2 cm** of Home respectively. The [progress log](docs/DEVELOPMENT_PROGRESS.md#final-gui-performance-refinement) records those runs separately from the manual results.

**Startup reliability verification.** Following the startup readiness and Gazebo process ownership corrections, the user manually verified that a fresh launch starts the mission and completes the autonomous workflow. Two additional instrumented fresh-shell GUI runs completed in **162.3 s** and **174.5 s** from launch; both were below the 180 s target and shut down the Gazebo server with the launch process. These are separate observations from the approved **2 min 23 s manual performance baseline**, which remains the project's reported manual benchmark. See the [startup reliability record](docs/DEVELOPMENT_PROGRESS.md#startup-reliability-follow-up) for details.

**Operating limits.** HSV detection targets a teal box under the simulated warehouse lighting and assumes no competing teal objects at pickup. The four joint arm uses position-only kinematics and depends on accurate base alignment for the grasp. Close docking uses station geometry and live sensors. The accelerated GUI profile requires WSLg with Mesa D3D12 support. The project was verified in simulation.

## Installation and Build

Use Ubuntu 24.04 with [ROS 2 Jazzy Desktop](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) and access to a graphical display. On WSL2, use WSLg for the Gazebo window. The ROS Jazzy Gazebo packages provide the Harmonic integration.

```bash
sudo apt update
sudo apt install git python3-colcon-common-extensions python3-opencv python3-numpy python3-yaml \
  ros-jazzy-ros-gz ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-gz-ros2-control \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-moveit \
  ros-jazzy-cv-bridge ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui

git clone https://github.com/Yash-05082006/Autonomous-Mobile-Manipulator.git
cd Autonomous-Mobile-Manipulator/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --parallel-workers 2
source install/setup.bash
```

## Run the Autonomous Mission

From the sourced workspace on a WSLg host with Mesa D3D12 acceleration:

```bash
ros2 launch robot_bringup autonomous_mission.launch.py wsl_gpu_gui:=true
```

On systems using the standard Gazebo renderer:

```bash
ros2 launch robot_bringup autonomous_mission.launch.py
```

Add `use_rviz:=true` to open the Nav2 visualization, or `start_mission:=false` to start the stack for inspection without starting the mission.
