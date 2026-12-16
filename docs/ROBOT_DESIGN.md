# Robot Mechanical Design and Environment Plan

## 1. Robot Mechanical Specifications (SI Units)

| Assembly | Parameter | Planned Value | Technical Justification |
|---|---|---|---|
| **Mobile Chassis** | Dimensions (`L x W x H`) | `0.42 x 0.32 x 0.12 m` | Compact footprint for indoor aisles; stable base for arm |
| **Mobile Chassis** | Mass | `6.0 kg` | Lowers center of mass to prevent tipping during arm extension |
| **Mobile Chassis** | Ground Clearance | `0.04 m` | Clears flat indoor floor without raising CoM unnecessarily |
| **Drive Wheels (4x)** | Radius / Width | `0.06 m` / `0.04 m` | Standard indoor wheel size; `0.4 kg` each (`1.6 kg` total) |
| **Drive Wheels (4x)** | Wheelbase / Track | `0.26 m` / `0.36 m` | 4-wheel skid-steer/differential layout; `0.02 m` chassis clearance |
| **Arm Mount Column** | Position / Height | `(0.08, 0.0, 0.16) m` / `0.14 m` | Forward-mounted so arm reaches `0.35 m` stations cleanly |
| **Joint 1 (`arm_base_joint`)** | Axis / Limits | `Z` / `[-2.97, +2.97] rad` | `±170 deg` waist rotation to align with box yaw |
| **Joint 2 (`shoulder_joint`)** | Axis / Limits / Link | `Y` / `[-1.57, +1.92] rad` / `0.22 m` | Reaches forward and upward from `z = 0.34 m` pivot |
| **Joint 3 (`elbow_joint`)** | Axis / Limits / Link | `Y` / `[-2.36, +2.36] rad` / `0.20 m` | Extends reach to `0.52 m` total from shoulder |
| **Joint 4 (`wrist_pitch_joint`)** | Axis / Limits / Link | `Y` / `[-1.92, +1.92] rad` / `0.10 m` | Keeps gripper horizontal during pick and place |
| **Parallel Gripper** | Finger Stroke / Opening | `0.0` to `0.04 m` per finger (`0.08 m` max) | `0.03 m` clearance over the `0.05 m` cargo box width |
| **2D LiDAR** | Position | `(0.16, 0.0, 0.19) m` | Front-top of chassis for unobstructed `240 deg` forward scan |
| **RGB-D Camera** | Position / Pitch | `(0.12, 0.08, 0.42) m` / `-12 deg` | Elevated above `0.35 m` station; `y = 0.08 m` clears arm pitch sweep |
| **IMU** | Position | `(0.0, 0.0, 0.10) m` | Centered inside chassis for angular velocity and orientation |

## 2. Preliminary Feasibility Checks

- **Vertical Geometry Consistency**: Wheel radius `0.06 m` (`z_axle = 0.06 m`), ground clearance `0.04 m` (`z_bottom = 0.04 m`), chassis height `0.12 m` (`z_top = 0.16 m`), column height `0.14 m` (`z = 0.30 m`), `J1` housing `0.04 m` (`z_shoulder = 0.34 m`).
- **Arm Reach Calculation (Preliminary)**:
  - Parking distance `d_park = 0.12 m` is measured from the robot front bumper (`x = +0.21 m`) to the near edge of the `0.35 m` high station (`0.60 x 0.60 m`).
  - Box center is `0.12 m` inward from the station edge at `z_box = 0.35 + 0.025 = 0.375 m`, giving `x_box = 0.21 + 0.12 + 0.12 = 0.45 m` in `base_link`.
  - Relative to shoulder (`x = +0.08 m, z = 0.34 m`), box center is `(dx = 0.37 m, dz = +0.035 m)`. With horizontal `0.10 m` wrist/TCP, wrist `J4` target is `(0.27 m, +0.035 m)` (`0.272 m` distance vs. `0.42 m` upper+forearm reach, `0.148 m` margin).
  - Pre-grasp (`dz = +0.105 m`, `0.278 m`), lift (`dz = +0.115 m`, `0.281 m`), and drop-off placement are all within joint limits without singularity.
- **Navigation Footprint**: Physical outer boundary is `0.42 x 0.40 m` (wheels at `y = ±0.20 m`; folded arm and carried box remain inside). With `0.03 m` safety margin, Nav2 polygonal footprint is `[[0.24, 0.23], [0.24, -0.23], [-0.24, -0.23], [-0.24, 0.23]]` (`0.48 x 0.46 m`, circumscribed radius `0.332 m`), leaving `0.686 m` turning clearance in the `1.35 m` central aisle.
- **RGB-D Camera FoV Check**: Mounted at `(0.12, 0.08, 0.42) m` with `-12 deg` pitch (`HFOV = 60 deg`, `VFOV = 45 deg`, range `0.20` to `5.0 m`). At `1.0 m` detection distance, vertical FoV spans `z = 0.0` to `0.605 m`; at `0.33 m` parked distance, optical axis hits `z = 0.350 m` and upper ray reaches `0.481 m`, keeping the `0.35` to `0.40 m` box fully visible while `y = 0.08 m` clears the `0.045 m` wide arm pitch plane.
- **Gripper Compatibility & Stability**: `0.08 m` max opening provides `0.015 m` clearance per side on the `0.05 m` box; `~9.0 kg` total mass shifts CoM by `< 0.003 m` when holding the `0.05 kg` box.
- **Transport Pose**: Arm folds over chassis (`J2 = -0.6 rad`, `J3 = +1.4 rad`) to keep CoM centered and avoid blocking the camera or LiDAR.

## 3. Robot Visual Concept

| Component | Colour / Finish |
|---|---|
| Chassis | Graphite grey (`#495057`) with subtle industrial yellow trim (`#FFC107`) |
| Arm Structure | Light grey (`#CED4DA` / `#ADB5BD`) |
| Wheels | Dark charcoal (`#343A40`) |
| Gripper | Dark metallic grey (`#343A40`) |
| Sensors (LiDAR, Camera, IMU) | Matte black (`#212529`) |
| Target Cargo Box | Turquoise Teal (`#00B8A9`) |

![Conceptual Robot Design](diagrams/robot_concept.svg)

## 4. Target Object: Turquoise Teal Industrial Cargo Box

Based on the visual style of the reference cargo container, simplified for reliable Gazebo grasping:

| Property | Planned Specification |
|---|---|
| Dimensions (`L x W x H`) | `0.08 x 0.05 x 0.05 m` |
| Mass | `0.05 kg` |
| Primary Colour | Turquoise Teal (`#00B8A9`, matte) |
| Visual Details | Thin darker teal lid (`0.008 m`), flush dark-red latch accents, small white ID label |
| Collision Geometry | Simple `0.08 x 0.05 x 0.05 m` box (`<box>`) with unobstructed `0.05 m` gripping faces |
| Preliminary Contact / Friction | `mu = 1.2`, `kp = 1e5`, `kd = 10.0` (paired with high-friction gripper pads) |

![Industrial Cargo Box Concept](diagrams/cargo_box_concept.svg)

## 5. Warehouse Simulation Layout

- **Room Size**: `8.0 m (X) x 6.0 m (Y)`, bounded by `1.5 m` high neutral grey walls (`x in [-4.0, +4.0]`, `y in [-3.0, +3.0]`).
- **Home Pose**: `(-2.5, 0.0, 0.0 rad)`.
- **Obstacles**: Shelf A at `(0.0, +0.65)` (`0.80 x 0.50 x 1.2 m`) directly intersects the straight Home-to-Pickup line (`y = +0.75` at `x = 0.0`), forcing Nav2 to plan an obstacle-avoiding detour; Shelf B at `(0.0, -1.20)` (`0.80 x 0.50 x 1.2 m`) forms a `1.35 m` central aisle (`y in [-0.95, +0.40]`) and leaves a `2.10 m` north passage.
- **Pickup Station**: `(2.5, +1.5)`, size `0.60 x 0.60 x 0.35 m` (surface height `0.35 m`), neutral tan/grey.
- **Drop-off Station**: `(2.5, -1.5)`, size `0.60 x 0.60 x 0.35 m` (surface height `0.35 m`), neutral grey with yellow trim.
- **Colour Isolation**: All warehouse surfaces use neutral greys/tans so no teal-coloured background causes false OpenCV detections.

![Warehouse Layout](diagrams/warehouse_layout.svg)
