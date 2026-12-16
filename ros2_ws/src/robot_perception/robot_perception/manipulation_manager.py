#!/usr/bin/env python3
"""RGB-D closed-loop fine positioning and MoveIt 2 pick-and-place manager."""

import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, TwistStamped, Pose
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, LaserScan
from shape_msgs.msg import SolidPrimitive
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    Constraints,
    JointConstraint,
    PlanningScene,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPositionIK
import tf2_ros
from tf2_geometry_msgs import do_transform_pose_stamped

ARM_JOINTS = ['arm_base_joint', 'shoulder_joint', 'elbow_joint', 'wrist_pitch_joint']
GRIPPER_JOINTS = ['gripper_left_finger_joint', 'gripper_right_finger_joint']
TRANSPORT_POSE = [0.0, -0.6000, 1.4000, 0.8000]


def solve_4dof_horizontal_ik(x_ee: float, y_ee: float, z_ee: float):
    """Compute exact 4-DOF joint angles for a horizontal gripper at (x_ee, y_ee, z_ee)."""
    dx_base = x_ee - 0.08
    q1 = math.atan2(y_ee, dx_base)
    r_horiz = math.hypot(dx_base, y_ee)
    l1, l2, l3 = 0.22, 0.20, 0.11
    wx = r_horiz - l3
    wz = z_ee - 0.34
    d2 = wx * wx + wz * wz
    c3 = (d2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    if abs(c3) > 1.0:
        return None
    q3 = math.acos(c3)
    th = math.atan2(wx, wz)
    alpha = math.atan2(l2 * math.sin(q3), l1 + l2 * math.cos(q3))
    q2 = th - alpha
    q4 = (math.pi / 2.0) - q2 - q3
    if not (-2.967 <= q1 <= 2.967 and -1.571 <= q2 <= 1.920
            and -2.356 <= q3 <= 2.356 and -1.920 <= q4 <= 1.920):
        return None
    return [q1, q2, q3, q4]


class ManipulationManager(Node):
    def __init__(self):
        super().__init__('manipulation_manager')
        self.box_pose = None
        self.box_rx_wall = 0.0
        self.js = None
        self.odom = None
        self.min_front_scan = float('inf')
        self.front_scan_points = []

        self.create_subscription(PoseStamped, '/detected_box_pose', self._box_cb, 10)
        self.create_subscription(JointState, '/joint_states', lambda m: setattr(self, 'js', m), 10)
        self.create_subscription(Odometry, '/diff_drive_controller/odom', lambda m: setattr(self, 'odom', m), 10)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)

        self.cmd_pub = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.move_client = ActionClient(self, MoveGroup, '/move_action')
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self.scene_client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')

    def _box_cb(self, msg: PoseStamped):
        self.box_pose = msg
        self.box_rx_wall = time.time()

    def _scan_cb(self, msg: LaserScan):
        vals = []
        pts = []
        for i, r in enumerate(msg.ranges):
            ang = msg.angle_min + i * msg.angle_increment
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                if abs(ang) <= 0.18:
                    vals.append(r)
                if abs(ang) <= 1.15:
                    pts.append((ang, r))
        self.min_front_scan = min(vals) if vals else float('inf')
        self.front_scan_points = pts

    def spin_for(self, sec: float):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def stop_base(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        for _ in range(4):
            self.cmd_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)

    def get_joints(self, names):
        if self.js is None:
            return []
        d = dict(zip(self.js.name, self.js.position))
        return [d.get(n, float('nan')) for n in names]

    def move_joints(self, group: str, names, values, vel_scale: float = 0.5) -> bool:
        if not self.move_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('/move_action unavailable')
            return False
        goal = MoveGroup.Goal()
        goal.request.group_name = group
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 5.0
        goal.request.max_velocity_scaling_factor = vel_scale
        goal.request.max_acceleration_scaling_factor = vel_scale
        c = Constraints()
        for n, v in zip(names, values):
            jc = JointConstraint()
            jc.joint_name = n
            jc.position = float(v)
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        goal.request.goal_constraints.append(c)
        goal.planning_options.plan_only = False

        fut = self.move_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        gh = fut.result()
        if not gh or not gh.accepted:
            return False
        rfut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rfut, timeout_sec=30.0)
        res = rfut.result()
        return bool(res and res.result.error_code.val == 1)

    def check_reachability(self, x: float, y: float, z: float) -> bool:
        if solve_4dof_horizontal_ik(x, y, z) is None:
            return False
        if not self.ik_client.wait_for_service(timeout_sec=5.0):
            return False
        req = GetPositionIK.Request()
        req.ik_request.group_name = 'arm'
        req.ik_request.ik_link_name = 'ee_link'
        req.ik_request.pose_stamped.header.frame_id = 'base_footprint'
        req.ik_request.pose_stamped.pose.position.x = float(x)
        req.ik_request.pose_stamped.pose.position.y = float(y)
        req.ik_request.pose_stamped.pose.position.z = float(z)
        req.ik_request.pose_stamped.pose.orientation.w = 1.0
        fut = self.ik_client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        res = fut.result()
        return bool(res and res.error_code.val == 1)

    def attach_box_in_scene(self, attach: bool):
        if not self.scene_client.wait_for_service(timeout_sec=5.0):
            return
        scene = PlanningScene()
        scene.is_diff = True
        aco = AttachedCollisionObject()
        aco.link_name = 'ee_link'
        aco.object.id = 'carried_cargo_box'
        aco.object.header.frame_id = 'ee_link'
        if attach:
            aco.object.operation = CollisionObject.ADD
            box = SolidPrimitive()
            box.type = SolidPrimitive.BOX
            box.dimensions = [0.08, 0.05, 0.05]
            p = Pose()
            p.orientation.w = 1.0
            aco.object.primitives.append(box)
            aco.object.primitive_poses.append(p)
            aco.touch_links = ['gripper_left_finger_link', 'gripper_right_finger_link', 'ee_link']
        else:
            aco.object.operation = CollisionObject.REMOVE
        scene.robot_state.attached_collision_objects.append(aco)
        scene.robot_state.is_diff = True
        req = ApplyPlanningScene.Request()
        req.scene = scene
        fut = self.scene_client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)

    def fine_align_to_box(self, target_x=0.47, target_y=0.0, tol=0.030, timeout_s=45.0):
        self.get_logger().info('Starting RGB-D closed-loop fine positioning...')
        # Wait for a fresh detection before entering control loop
        self.box_pose = None
        wait_end = time.time() + 4.0
        while time.time() < wait_end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.box_pose is not None and (time.time() - self.box_rx_wall) <= 2.0:
                break
        else:
            self.stop_base()
            self.get_logger().warn('No fresh box pose received before fine positioning')
            return False, None

        start = time.time()
        last_log = start
        while time.time() - start < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.box_pose is None or (time.time() - self.box_rx_wall) > 3.0:
                self.stop_base()
                self.get_logger().warn('Target lost or stale during fine positioning')
                return False, None

            if self.min_front_scan < 0.10:
                self.stop_base()
                self.get_logger().warn(f'LiDAR safety stop triggered ({self.min_front_scan:.3f} m)')
                return False, None

            bx = self.box_pose.pose.position.x
            by = self.box_pose.pose.position.y
            err_x = bx - target_x
            err_y = by - target_y
            yaw_err = math.atan2(by, bx)

            if abs(err_x) <= tol and abs(err_y) <= tol:
                self.stop_base()
                self.spin_for(0.8)
                self.box_pose = None
                recheck_end = time.time() + 1.5
                while time.time() < recheck_end:
                    rclpy.spin_once(self, timeout_sec=0.05)
                    if self.box_pose is not None:
                        break
                if self.box_pose is not None:
                    sbx = self.box_pose.pose.position.x
                    sby = self.box_pose.pose.position.y
                    if abs(sbx - target_x) <= tol and abs(sby - target_y) <= tol:
                        return True, self.box_pose
                    self.get_logger().info(
                        f'Fine align settled outside tol: ({sbx:.3f}, {sby:.3f}), adjusting...'
                    )
                    continue
                return False, None

            now = time.time()
            if now - last_log >= 3.0:
                self.get_logger().info(
                    f'Fine align: box=({bx:.3f}, {by:.3f}), yaw_err={yaw_err:.3f}, scan={self.min_front_scan:.3f}'
                )
                last_log = now

            cmd = TwistStamped()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.header.frame_id = 'base_footprint'
            moving_linear = abs(yaw_err) < 0.25 and abs(err_x) > tol
            if moving_linear:
                raw_v = 0.55 * err_x
                max_v = 0.08 if abs(err_x) < 0.10 else 0.12
                cmd.twist.linear.x = math.copysign(max(0.06, min(max_v, abs(raw_v))), raw_v)
            if abs(err_y) > tol:
                raw_w = 1.4 * yaw_err
                min_w = 0.06 if moving_linear else 0.22
                cmd.twist.angular.z = math.copysign(max(min_w, min(0.38, abs(raw_w))), raw_w)
            self.cmd_pub.publish(cmd)

        self.stop_base()
        return False, None

    def pick_detected_box(self) -> bool:
        ok, pose = self.fine_align_to_box()
        if not ok or pose is None:
            self.get_logger().error('Fine positioning failed')
            return False

        bx = pose.pose.position.x
        by = pose.pose.position.y
        bz = max(0.386, min(0.41, pose.pose.position.z + 0.012))

        if not self.check_reachability(bx, by, bz):
            self.get_logger().error(f'Target ({bx:.3f}, {by:.3f}, {bz:.3f}) outside MoveIt reach')
            return False

        q_pre = solve_4dof_horizontal_ik(bx, by, bz + 0.09)
        q_grasp = solve_4dof_horizontal_ik(bx, by, bz)
        q_lift = solve_4dof_horizontal_ik(bx, by, bz + 0.09)
        if not (q_pre and q_grasp and q_lift):
            return False

        if not self.move_joints('gripper', GRIPPER_JOINTS, [0.04, 0.04]):
            return False
        if not self.move_joints('arm', ARM_JOINTS, q_pre):
            return False
        if not self.move_joints('arm', ARM_JOINTS, q_grasp, vel_scale=0.35):
            return False
        if not self.move_joints('gripper', GRIPPER_JOINTS, [0.008, 0.008], vel_scale=0.35):
            return False
        self.spin_for(0.5)
        if not self.move_joints('arm', ARM_JOINTS, q_lift, vel_scale=0.35):
            return False
        self.spin_for(0.5)

        fingers = self.get_joints(GRIPPER_JOINTS)
        opening = sum(fingers) if len(fingers) == 2 else 0.0
        if len(fingers) != 2 or min(fingers) < 0.015 or not (0.045 <= opening <= 0.056):
            self.get_logger().error(
                f'Grasp verification failed: fingers={fingers}, opening={opening:.4f}m (expected 0.045..0.056 m)'
            )
            return False

        self.attach_box_in_scene(True)
        if not self.move_joints('arm', ARM_JOINTS, TRANSPORT_POSE):
            return False
        self.get_logger().info(f'Physical grasp & lift verified (fingers={[round(f, 4) for f in fingers]})')
        return True

    def place_box(self) -> bool:
        self.align_to_station_lidar(target_lidar_dist=0.17, tol=0.025)
        self.stop_base()
        q_pre = solve_4dof_horizontal_ik(0.45, 0.0, 0.465)
        q_place = solve_4dof_horizontal_ik(0.45, 0.0, 0.390)
        q_retreat = solve_4dof_horizontal_ik(0.37, 0.0, 0.450)
        if not self.move_joints('arm', ARM_JOINTS, q_pre):
            return False
        if not self.move_joints('arm', ARM_JOINTS, q_place, vel_scale=0.35):
            return False
        if not self.move_joints('gripper', GRIPPER_JOINTS, [0.04, 0.04], vel_scale=0.35):
            return False
        self.attach_box_in_scene(False)
        self.spin_for(0.3)
        if not self.move_joints('arm', ARM_JOINTS, q_retreat):
            return False
        return self.move_joints('arm', ARM_JOINTS, TRANSPORT_POSE)

    def face_map_point(self, map_x: float, map_y: float, tol=0.06, timeout_s=15.0) -> bool:
        """Rotate in place to face a known map-frame station center before LiDAR approach."""
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.pose.position.x = float(map_x)
        p.pose.position.y = float(map_y)
        p.pose.orientation.w = 1.0
        start = time.time()
        while time.time() - start < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
            try:
                tf = self.tf_buffer.lookup_transform('base_footprint', 'map', rclpy.time.Time())
                local_p = do_transform_pose_stamped(p, tf)
            except Exception:
                continue
            yaw_err = math.atan2(local_p.pose.position.y, local_p.pose.position.x)
            if abs(yaw_err) <= tol:
                self.stop_base()
                self.get_logger().info(f'Facing map ({map_x:.2f}, {map_y:.2f}), yaw_err={yaw_err:.3f}')
                return True
            cmd = TwistStamped()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.header.frame_id = 'base_footprint'
            raw_w = 1.5 * yaw_err
            cmd.twist.angular.z = math.copysign(max(0.20, min(0.45, abs(raw_w))), raw_w)
            self.cmd_pub.publish(cmd)
        self.stop_base()
        self.get_logger().warn(f'Timeout facing map ({map_x:.2f}, {map_y:.2f})')
        return False

    def backup_by_odom(self, dist: float = 0.35, speed: float = 0.12, timeout_s: float = 8.0) -> bool:
        """Drive forward or backward a closed-loop odometry distance."""
        return self._drive_odom(-abs(dist), speed=speed, timeout_s=timeout_s)

    def _drive_odom(self, signed_dist: float, speed: float = 0.12, timeout_s: float = 8.0) -> bool:
        if self.odom is None:
            return False
        sx = self.odom.pose.pose.position.x
        sy = self.odom.pose.pose.position.y
        target = abs(signed_dist)
        if target < 0.01:
            return True
        vel_x = math.copysign(abs(speed), signed_dist)
        start = time.time()
        while time.time() - start < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
            cx = self.odom.pose.pose.position.x
            cy = self.odom.pose.pose.position.y
            if math.hypot(cx - sx, cy - sy) >= target:
                self.stop_base()
                return True
            cmd = TwistStamped()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.header.frame_id = 'base_footprint'
            cmd.twist.linear.x = vel_x
            self.cmd_pub.publish(cmd)
        self.stop_base()
        return False

    def _rotate_odom(self, delta_yaw: float, tol: float = 0.06, timeout_s: float = 8.0) -> bool:
        if self.odom is None:
            return False
        def get_yaw():
            q = self.odom.pose.pose.orientation
            return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        def norm(a):
            return math.atan2(math.sin(a), math.cos(a))
        target_yaw = norm(get_yaw() + delta_yaw)
        start = time.time()
        while time.time() - start < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
            err = norm(target_yaw - get_yaw())
            if abs(err) <= tol:
                self.stop_base()
                return True
            cmd = TwistStamped()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.header.frame_id = 'base_footprint'
            raw_w = 1.6 * err
            cmd.twist.angular.z = math.copysign(max(0.24, min(0.55, abs(raw_w))), raw_w)
            self.cmd_pub.publish(cmd)
        self.stop_base()
        return False

    def _station_wall_yaw_error(self):
        near = [(ang, r) for ang, r in self.front_scan_points if 0.12 <= r <= 1.15]
        if len(near) < 6:
            return None
        min_r = min(r for _, r in near)
        pts = [(r * math.cos(ang), r * math.sin(ang)) for ang, r in near if r <= min_r + 0.12]
        if len(pts) < 6:
            return None
        xm = sum(x for x, _ in pts) / len(pts)
        ym = sum(y for _, y in pts) / len(pts)
        denom = sum((y - ym) ** 2 for _, y in pts)
        if denom < 1e-4:
            return None
        slope = sum((x - xm) * (y - ym) for x, y in pts) / denom
        return -math.atan(slope)

    def get_station_center_y(self):
        """Estimate lateral offset (m) to the center of the 0.60 m flat station front face."""
        pts = [(r * math.cos(ang), r * math.sin(ang)) for ang, r in self.front_scan_points if 0.12 <= r <= 1.25]
        if len(pts) < 6:
            return None
        x_min = min(x for x, _ in pts)
        front_ys = [y for x, y in pts if abs(x - x_min) <= 0.06]
        if len(front_ys) < 6:
            return None
        return 0.5 * (min(front_ys) + max(front_ys))

    def center_on_station_lidar(self) -> bool:
        """Square up to the station front face and sidestep to its lateral midpoint."""
        self.align_perpendicular_to_station_lidar()
        for _ in range(10):
            rclpy.spin_once(self, timeout_sec=0.05)
            yc = self.get_station_center_y()
            if yc is not None:
                self.get_logger().info(f'Station front-face midpoint y={yc:.3f} m')
                if abs(yc) > 0.07:
                    self.center_laterally_on_box(yc)
                return True
        return False

    def align_perpendicular_to_station_lidar(self, tol: float = 0.05, timeout_s: float = 10.0) -> bool:
        """Rotate in place using 2D LiDAR line-fit so the robot faces the flat station wall squarely."""
        start = time.time()
        while time.time() - start < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
            err = self._station_wall_yaw_error()
            if err is None:
                continue
            if abs(err) <= tol:
                self.stop_base()
                self.get_logger().info(f'Station perpendicular aligned (yaw_err={err:.3f} rad)')
                return True
            cmd = TwistStamped()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.header.frame_id = 'base_footprint'
            raw_w = 1.5 * err
            cmd.twist.angular.z = math.copysign(max(0.22, min(0.45, abs(raw_w))), raw_w)
            self.cmd_pub.publish(cmd)
        self.stop_base()
        return False

    def center_laterally_on_box(self, by: float) -> bool:
        """Execute a closed-loop lateral sidestep so the robot faces the cargo box head-on."""
        if abs(by) <= 0.06:
            return True
        self.get_logger().info(f'Lateral centering for offset by={by:.3f} m...')
        if self.min_front_scan < 0.32:
            self._drive_odom(-0.20)
        turn = math.copysign(math.pi / 2.0, by)
        self._rotate_odom(turn)
        self._drive_odom(abs(by))
        self._rotate_odom(-turn)
        self.align_perpendicular_to_station_lidar()
        return True

    def align_to_station_lidar(self, target_lidar_dist=0.17, tol=0.025, timeout_s=30.0) -> bool:
        """Center on and approach the nearby drop-off station (<1.25 m) using 2D LiDAR."""
        start = time.time()
        last_log = start
        while time.time() - start < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
            near = [(ang, r) for ang, r in self.front_scan_points if r <= 1.25]
            if not near:
                self.stop_base()
                self.get_logger().warn('No drop-off station detected within 1.25 m front scan sector')
                return False

            min_r = min(r for _, r in near)
            cluster = sorted(ang for ang, r in near if r <= min_r + 0.08)
            ang_center = cluster[len(cluster) // 2]
            front_d = self.min_front_scan
            if not math.isfinite(front_d) or front_d > 1.25:
                front_d = min_r

            err_d = front_d - target_lidar_dist
            if abs(ang_center) <= 0.10 and abs(err_d) <= tol:
                self.stop_base()
                self.get_logger().info(
                    f'Drop-off LiDAR aligned: front_dist={front_d:.3f} m, ang={ang_center:.3f} rad'
                )
                return True

            now = time.time()
            if now - last_log >= 3.0:
                self.get_logger().info(
                    f'Drop-off align: front_dist={front_d:.3f} m, ang={ang_center:.3f} rad'
                )
                last_log = now

            cmd = TwistStamped()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.header.frame_id = 'base_footprint'
            moving_linear = abs(ang_center) < 0.22 and abs(err_d) > tol
            if moving_linear:
                raw_v = 0.5 * err_d
                cmd.twist.linear.x = math.copysign(max(0.07, min(0.14, abs(raw_v))), raw_v)
            if abs(ang_center) > 0.08:
                raw_w = 1.4 * ang_center
                min_w = 0.06 if moving_linear else 0.22
                cmd.twist.angular.z = math.copysign(max(min_w, min(0.38, abs(raw_w))), raw_w)
            self.cmd_pub.publish(cmd)
        self.stop_base()
        self.get_logger().warn('Timeout aligning to drop-off station via LiDAR')
        return False

    def drive_to_odom_pose(self, tx: float, ty: float, tyaw: float, timeout_s=60.0) -> bool:
        """Continuous closed-loop differential-drive transit using wheel odometry."""
        def norm_angle(a):
            return math.atan2(math.sin(a), math.cos(a))

        start = time.time()
        phase = 'rotate_to_goal'
        while time.time() - start < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.odom is None:
                continue
            px = self.odom.pose.pose.position.x
            py = self.odom.pose.pose.position.y
            q = self.odom.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

            dx, dy = tx - px, ty - py
            dist = math.hypot(dx, dy)
            cmd = TwistStamped()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.header.frame_id = 'base_footprint'

            if phase == 'rotate_to_goal':
                if dist < 0.08:
                    phase = 'align_yaw'
                    continue
                heading_err = norm_angle(math.atan2(dy, dx) - yaw)
                if abs(heading_err) < 0.12:
                    phase = 'drive'
                    continue
                cmd.twist.angular.z = max(-0.45, min(0.45, 1.2 * heading_err))
            elif phase == 'drive':
                if dist < 0.08:
                    phase = 'align_yaw'
                    continue
                if self.min_front_scan < 0.25:
                    self.stop_base()
                    self.get_logger().warn(f'Obstacle ahead during transit ({self.min_front_scan:.2f} m)')
                    return False
                heading_err = norm_angle(math.atan2(dy, dx) - yaw)
                cmd.twist.linear.x = max(0.05, min(0.22, 0.5 * dist))
                cmd.twist.angular.z = max(-0.35, min(0.35, 1.2 * heading_err))
            elif phase == 'align_yaw':
                yaw_err = norm_angle(tyaw - yaw)
                if abs(yaw_err) < 0.06:
                    self.stop_base()
                    return True
                cmd.twist.angular.z = max(-0.40, min(0.40, 1.2 * yaw_err))

            self.cmd_pub.publish(cmd)

        self.stop_base()
        return False


def main():
    rclpy.init()
    node = ManipulationManager()
    node.spin_for(2.0)
    ok = node.pick_detected_box()
    print(f'PICK_RESULT: {ok}')
    if ok:
        ok_p = node.place_box()
        print(f'PLACE_RESULT: {ok_p}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
