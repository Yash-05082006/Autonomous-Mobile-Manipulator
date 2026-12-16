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

        self.create_subscription(PoseStamped, '/detected_box_pose', self._box_cb, 10)
        self.create_subscription(JointState, '/joint_states', lambda m: setattr(self, 'js', m), 10)
        self.create_subscription(Odometry, '/diff_drive_controller/odom', lambda m: setattr(self, 'odom', m), 10)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)

        self.cmd_pub = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.move_client = ActionClient(self, MoveGroup, '/move_action')
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self.scene_client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')

    def _box_cb(self, msg: PoseStamped):
        self.box_pose = msg
        self.box_rx_wall = time.time()

    def _scan_cb(self, msg: LaserScan):
        vals = []
        for i, r in enumerate(msg.ranges):
            ang = msg.angle_min + i * msg.angle_increment
            if abs(ang) <= 0.18 and math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                vals.append(r)
        self.min_front_scan = min(vals) if vals else float('inf')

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

    def fine_align_to_box(self, target_x=0.45, target_y=0.0, tol=0.025, timeout_s=25.0):
        self.get_logger().info('Starting RGB-D closed-loop fine positioning...')
        start = time.time()
        while time.time() - start < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.box_pose is None or (time.time() - self.box_rx_wall) > 1.0:
                self.stop_base()
                self.get_logger().warn('Target lost or stale during fine positioning')
                return False, None

            if self.min_front_scan < 0.14:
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
                self.spin_for(0.4)
                return True, self.box_pose

            cmd = TwistStamped()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.header.frame_id = 'base_footprint'
            cmd.twist.angular.z = max(-0.35, min(0.35, 1.2 * yaw_err))
            if abs(yaw_err) < 0.25:
                cmd.twist.linear.x = max(-0.10, min(0.12, 0.45 * err_x))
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
        bz = max(0.375, min(0.41, pose.pose.position.z + 0.005))

        if not self.check_reachability(bx, by, bz):
            self.get_logger().error(f'Target ({bx:.3f}, {by:.3f}, {bz:.3f}) outside MoveIt reach')
            return False

        q_pre = solve_4dof_horizontal_ik(bx - 0.08, by, bz)
        q_grasp = solve_4dof_horizontal_ik(bx, by, bz)
        q_lift = solve_4dof_horizontal_ik(bx, by, bz + 0.08)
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

    def align_to_station_lidar(self, target_lidar_dist=0.17, tol=0.025, timeout_s=15.0) -> bool:
        """Adjust base distance to the drop-off station using front LiDAR readings."""
        start = time.time()
        while time.time() - start < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
            d = self.min_front_scan
            if not math.isfinite(d) or d > 1.5:
                continue
            err = d - target_lidar_dist
            if abs(err) <= tol:
                self.stop_base()
                return True
            cmd = TwistStamped()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.header.frame_id = 'base_footprint'
            cmd.twist.linear.x = max(-0.08, min(0.10, 0.4 * err))
            self.cmd_pub.publish(cmd)
        self.stop_base()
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
