#!/usr/bin/env python3
"""Finite state machine mission coordinator for the Autonomous Mobile Manipulator."""

import math
import os
import time
from enum import Enum, auto
import yaml

import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.srv import Toggle
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool
from lifecycle_msgs.srv import GetState
from moveit_msgs.srv import GetPlanningScene

from robot_perception.manipulation_manager import (
    ARM_JOINTS,
    GRIPPER_JOINTS,
    TRANSPORT_POSE,
    ManipulationManager,
    solve_4dof_horizontal_ik,
)


class MissionState(Enum):
    INITIALIZE = auto()
    NAVIGATE_TO_PICKUP = auto()
    DETECT_OBJECT = auto()
    FINE_ALIGNMENT = auto()
    PICK_OBJECT = auto()
    VERIFY_GRASP = auto()
    TRANSPORT_POSE_CARRY = auto()
    NAVIGATE_TO_DROPOFF = auto()
    DROPOFF_ALIGNMENT = auto()
    PLACE_OBJECT = auto()
    VERIFY_PLACEMENT = auto()
    TRANSPORT_POSE_RETURN = auto()
    RETURN_HOME = auto()
    MISSION_COMPLETE = auto()
    SAFE_FAIL = auto()


def make_map_pose(node, goal_dict) -> PoseStamped:
    p = PoseStamped()
    p.header.frame_id = goal_dict.get('frame_id', 'map')
    p.header.stamp = node.get_clock().now().to_msg()
    p.pose.position.x = float(goal_dict['x'])
    p.pose.position.y = float(goal_dict['y'])
    yaw = float(goal_dict.get('yaw', 0.0))
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p


class AutonomousMissionCoordinator:
    def __init__(self):
        self.mgr = ManipulationManager()
        self.nav = BasicNavigator()
        sim_time_param = [Parameter('use_sim_time', Parameter.Type.BOOL, True)]
        self.mgr.set_parameters(sim_time_param)
        self.nav.set_parameters(sim_time_param)

        self.mgr.declare_parameter('max_retries', 2)
        self.mgr.declare_parameter('nav_timeout_s', 360.0)
        self.mgr.declare_parameter('detect_timeout_s', 6.0)
        self.mgr.declare_parameter('init_timeout_s', 90.0)

        self.max_retries = int(self.mgr.get_parameter('max_retries').value)
        self.nav_timeout = float(self.mgr.get_parameter('nav_timeout_s').value)
        self.detect_timeout = float(self.mgr.get_parameter('detect_timeout_s').value)
        self.init_timeout = float(self.mgr.get_parameter('init_timeout_s').value)

        goals_path = os.path.join(
            get_package_share_directory('robot_navigation'),
            'config',
            'navigation_goals.yaml',
        )
        with open(goals_path, 'r') as f:
            self.goals = yaml.safe_load(f)['navigation_goals']

        self.has_detector_status = False
        self.has_imu = False
        self.box_detected_flag = False

        self.mgr.create_subscription(Imu, '/imu/data', lambda _: setattr(self, 'has_imu', True), qos_profile_sensor_data)
        self.mgr.create_subscription(Bool, '/box_detected', self._det_cb, 10)
        self.ps_client = self.mgr.create_client(GetPlanningScene, '/get_planning_scene')
        self.cm_toggle_client = self.mgr.create_client(Toggle, '/collision_monitor/toggle')

        self.state = MissionState.INITIALIZE
        self.started = time.monotonic()
        self.fail_reason = ''
        self.detected_box = None

    def _det_cb(self, msg: Bool):
        self.has_detector_status = True
        self.box_detected_flag = bool(msg.data)

    def log(self, msg: str):
        sim_s = self.mgr.get_clock().now().nanoseconds * 1e-9
        elapsed = time.monotonic() - self.started
        self.mgr.get_logger().info(f'[MISSION t={sim_s:.2f}s wall={elapsed:.2f}s] {msg}')

    def enter(self, state: MissionState):
        self.state = state
        self.log(state.name)

    def fail(self, reason: str):
        self.mgr.stop_base()
        self.set_collision_monitor(True)
        self.fail_reason = reason
        self.mgr.get_logger().error(f'[MISSION] FAILURE: {reason}')
        self.state = MissionState.SAFE_FAIL

    def set_collision_monitor(self, enabled: bool) -> bool:
        """Toggle Nav2 collision_monitor safety polygon around close station docking."""
        if not self.cm_toggle_client.wait_for_service(timeout_sec=2.0):
            return False
        req = Toggle.Request()
        req.enable = enabled
        fut = self.cm_toggle_client.call_async(req)
        rclpy.spin_until_future_complete(self.mgr, fut, timeout_sec=3.0)
        res = fut.result()
        state_str = 'ENABLED' if enabled else 'DISABLED (docking)'
        if res is not None and res.success:
            self.log(f'Collision monitor {state_str}')
            return True
        return False

    def _navigate(self, goal_key: str, check_cargo: bool = False) -> bool:
        for attempt in range(1, self.max_retries + 2):
            self.nav.goToPose(make_map_pose(self.nav, self.goals[goal_key]))
            start = time.time()
            while not self.nav.isTaskComplete():
                rclpy.spin_once(self.mgr, timeout_sec=0.1)
                rclpy.spin_once(self.nav, timeout_sec=0.05)

                if check_cargo:
                    fingers = self.mgr.get_joints(GRIPPER_JOINTS)
                    if len(fingers) == 2 and sum(fingers) < 0.040:
                        self.nav.cancelTask()
                        self.mgr.stop_base()
                        self.log(f'Cargo lost during transit (fingers={fingers})')
                        return False

                if time.time() - start > self.nav_timeout:
                    self.nav.cancelTask()
                    self.mgr.stop_base()
                    self.log(f'Navigation timeout to {goal_key} (attempt {attempt})')
                    break

            res = self.nav.getResult()
            if res == TaskResult.SUCCEEDED:
                self.mgr.stop_base()
                return True
            self.log(f'Navigation to {goal_key} ended with {res.name} (attempt {attempt})')
        return False

    def _wait_for_ready(self, is_ready, timeout_sec: float) -> bool:
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and not is_ready():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            rclpy.spin_once(self.mgr, timeout_sec=min(remaining, 0.1))
        return rclpy.ok()

    def _initialize(self) -> bool:
        self.log('Checking system readiness...')
        deadline = time.time() + self.init_timeout
        while time.time() < deadline:
            rclpy.spin_once(self.mgr, timeout_sec=0.1)
            sensors_ok = (
                self.mgr.js is not None
                and self.mgr.odom is not None
                and self.has_detector_status
                and self.mgr.front_scan_points
                and self.has_imu
                and self.mgr.count_publishers('/box_detected') > 0
                and self.mgr.get_clock().now().nanoseconds > 0
            )
            if sensors_ok:
                break
        else:
            self.fail('Timed out waiting for sensors, joint_states, or clock')
            return False

        if not self._wait_for_ready(self.mgr.move_client.server_is_ready, 20.0):
            self.fail('MoveIt /move_action unavailable')
            return False
        if not self._wait_for_ready(self.ps_client.service_is_ready, 10.0):
            self.fail('MoveIt /get_planning_scene unavailable')
            return False

        # AMCL is seeded with the simulator spawn pose in nav2_params.yaml.
        # Confirm lifecycle activation and the resulting transform before transit.
        self.log('Waiting for Nav2 & AMCL activation...')
        for name in ('amcl', 'bt_navigator', 'collision_monitor'):
            cli = self.mgr.create_client(GetState, f'/{name}/get_state')
            active = False
            try:
                if self._wait_for_ready(cli.service_is_ready, 10.0):
                    deadline = time.monotonic() + 30.0
                    while time.monotonic() < deadline:
                        future = cli.call_async(GetState.Request())
                        rclpy.spin_until_future_complete(self.mgr, future, timeout_sec=1.0)
                        result = future.result()
                        if result is not None and result.current_state.label == 'active':
                            active = True
                            break
                        self.mgr.spin_for(0.1)
            finally:
                cli.destroy()
            if not active:
                self.fail(f'{name} did not activate')
                return False
        if not self.mgr.tf_buffer.can_transform('map', 'base_footprint', rclpy.time.Time()):
            self.fail('Map to base transform unavailable')
            return False
        self.log('Nav2 & AMCL active')

        req = GetPlanningScene.Request()
        req.components.components = req.components.WORLD_OBJECT_GEOMETRY
        fut = self.ps_client.call_async(req)
        rclpy.spin_until_future_complete(self.mgr, fut, timeout_sec=10.0)
        result = fut.result()
        if result is None:
            self.fail('MoveIt planning scene did not respond')
            return False
        objs = {co.id for co in result.scene.world.collision_objects}
        if not {'pickup_station', 'dropoff_station'}.issubset(objs):
            self.mgr.get_logger().warn(f'Planning scene objects: {objs}')

        if not self.mgr.move_joints('arm', ARM_JOINTS, TRANSPORT_POSE):
            self.fail('Failed to move arm to initial transport pose')
            return False

        self.log('System ready')
        return True

    def _detect_object(self) -> bool:
        scan_vels = [0.0, 0.45, 0.45]
        for attempt in range(1, self.max_retries + 2):
            self.mgr.box_pose = None
            wz = scan_vels[min(attempt - 1, len(scan_vels) - 1)]
            end = time.time() + self.detect_timeout
            while time.time() < end:
                if wz != 0.0:
                    cmd = TwistStamped()
                    cmd.header.stamp = self.mgr.get_clock().now().to_msg()
                    cmd.header.frame_id = 'base_footprint'
                    cmd.twist.angular.z = wz
                    self.mgr.cmd_pub.publish(cmd)
                self.mgr._spin_drain(0.03)
                if self.mgr.box_pose is not None and self.box_detected_flag:
                    self.mgr.stop_base()
                    self.detected_box = self.mgr.box_pose
                    p = self.detected_box.pose.position
                    self.log(f'Cargo box detected at ({p.x:.3f}, {p.y:.3f}, {p.z:.3f})')
                    return True
            self.mgr.stop_base()
            self.log(f'Detection attempt {attempt} timed out')
        return False

    def _fine_align_and_check_reach(self) -> bool:
        target_x = 0.445
        for attempt in range(1, self.max_retries + 2):
            if self.detected_box is not None and abs(self.detected_box.pose.position.y) > 0.06:
                p = self.detected_box.pose.position
                forward = min(p.x - target_x - 0.015, self.mgr.min_front_scan - 0.16)
                if not self.mgr.center_laterally_on_box(p.y, forward=forward):
                    self.log('Lateral correction incomplete; reacquiring the box pose')
                self.detected_box = None
            ok, pose = self.mgr.fine_align_to_box(target_x=target_x, target_y=0.0, tol=0.025)
            if ok and pose is not None:
                bx = pose.pose.position.x
                by = pose.pose.position.y
                bz = max(0.386, min(0.41, pose.pose.position.z + 0.012))
                if self.mgr.check_reachability(bx, by, bz):
                    self.detected_box = pose
                    self.log(f'Fine alignment successful: box at ({bx:.3f}, {by:.3f}, {bz:.3f})')
                    return True
                self.log(f'Box ({bx:.3f}, {by:.3f}, {bz:.3f}) out of MoveIt reach (attempt {attempt})')
            else:
                self.log(f'Fine alignment failed (attempt {attempt})')
        return False

    def _pick_and_verify(self) -> bool:
        bx = self.detected_box.pose.position.x
        by = self.detected_box.pose.position.y
        bz = max(0.386, min(0.41, self.detected_box.pose.position.z + 0.012))

        q_pre = solve_4dof_horizontal_ik(bx, by, bz + 0.09)
        q_grasp = solve_4dof_horizontal_ik(bx, by, bz)
        q_lift = solve_4dof_horizontal_ik(bx, by, bz + 0.09)
        if not (q_pre and q_grasp and q_lift):
            return False

        self.enter(MissionState.PICK_OBJECT)
        if not self.mgr.move_joints('gripper', GRIPPER_JOINTS, [0.04, 0.04]):
            return False
        if not self.mgr.move_joints('arm', ARM_JOINTS, q_pre):
            return False
        if not self.mgr.move_joints('arm', ARM_JOINTS, q_grasp, vel_scale=0.35):
            return False
        if not self.mgr.move_joints('gripper', GRIPPER_JOINTS, [0.008, 0.008], vel_scale=0.35):
            return False
        self.mgr.spin_for(0.5)
        if not self.mgr.move_joints('arm', ARM_JOINTS, q_lift, vel_scale=0.35):
            return False
        self.mgr.spin_for(0.5)

        self.enter(MissionState.VERIFY_GRASP)
        fingers = self.mgr.get_joints(GRIPPER_JOINTS)
        opening = sum(fingers) if len(fingers) == 2 else 0.0
        if len(fingers) != 2 or min(fingers) < 0.015 or not (0.045 <= opening <= 0.056):
            self.log(f'Grasp verification failed: fingers={fingers}, opening={opening:.4f} m')
            self.mgr.move_joints('gripper', GRIPPER_JOINTS, [0.04, 0.04])
            self.mgr.move_joints('arm', ARM_JOINTS, TRANSPORT_POSE)
            return False

        self.mgr.attach_box_in_scene(True)
        self.log(f'Cargo box picked successfully (opening={opening:.4f} m)')
        return True

    def _place_and_verify(self) -> bool:
        self.enter(MissionState.DROPOFF_ALIGNMENT)
        if not self.mgr.center_on_station_lidar():
            return False
        if not self.mgr.align_to_station_lidar(target_lidar_dist=0.15, tol=0.025):
            self.log('Drop-off LiDAR alignment failed')
            return False
        self.mgr.stop_base()
        if self.mgr.min_front_scan > 0.35:
            self.log(f'Drop-off station not detected ahead (scan={self.mgr.min_front_scan:.2f} m)')
            return False

        self.enter(MissionState.PLACE_OBJECT)
        q_pre = solve_4dof_horizontal_ik(0.46, 0.0, 0.465)
        q_place = solve_4dof_horizontal_ik(0.46, 0.0, 0.402)
        q_retreat = solve_4dof_horizontal_ik(0.37, 0.0, 0.455)
        if not self.mgr.move_joints('arm', ARM_JOINTS, q_pre):
            return False
        if not self.mgr.move_joints('arm', ARM_JOINTS, q_place, vel_scale=0.35):
            return False
        if not self.mgr.move_joints(
            'gripper', GRIPPER_JOINTS, [0.04, 0.04], vel_scale=0.35, retry_invalid_start=True,
        ):
            return False
        self.mgr.attach_box_in_scene(False)
        self.mgr.spin_for(0.6)
        if not self.mgr.move_joints('arm', ARM_JOINTS, q_retreat):
            return False

        self.enter(MissionState.TRANSPORT_POSE_RETURN)
        if not self.mgr.move_joints('arm', ARM_JOINTS, TRANSPORT_POSE):
            return False

        # Back clear of station inflation zone (also places station box inside RGB-D vertical FOV)
        if not self.mgr.backup_by_odom(0.35):
            return False

        self.enter(MissionState.VERIFY_PLACEMENT)
        fingers = self.mgr.get_joints(GRIPPER_JOINTS)
        if len(fingers) != 2 or sum(fingers) < 0.058:
            self.log(f'Gripper did not open cleanly after placement (fingers={fingers})')
            return False

        for attempt in range(2):
            if attempt:
                if self.mgr.min_front_scan < 0.35:
                    break
                self.log('Placement not visible from the first view; checking from a second heading')
                if not self.mgr.rotate_for_placement_view():
                    break
            pose = self.mgr._wait_fresh_box(timeout_s=2.5)
            if pose is not None:
                p = pose.pose.position
                if 0.45 <= p.x <= 1.25 and p.z >= 0.30:
                    self.log(
                        f'Cargo box placed on Drop-off station (verified at '
                        f'({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) m)'
                    )
                    return True
        self.log('Placement verification failed: cargo box not observed on Drop-off station')
        return False

    def run(self) -> int:
        if not self._initialize():
            return 1

        self.enter(MissionState.NAVIGATE_TO_PICKUP)
        self.log('Navigating to Pickup')
        if not self._navigate('pickup_approach'):
            self.fail('Failed to navigate to Pickup')
            return 1

        if not self.set_collision_monitor(False):
            self.fail('Could not switch collision monitor to pickup docking mode')
            return 1
        if not self.mgr.align_perpendicular_to_station_lidar():
            self.fail('Could not align to pickup station')
            return 1

        pick_success = False
        for cycle in range(1, self.max_retries + 2):
            self.enter(MissionState.DETECT_OBJECT)
            if not self._detect_object():
                self.fail('Cargo box not detected at Pickup')
                return 1

            self.enter(MissionState.FINE_ALIGNMENT)
            if not self._fine_align_and_check_reach():
                self.fail('Fine alignment or reachability check failed')
                return 1

            if self._pick_and_verify():
                pick_success = True
                break
            self.log(f'Retrying detection and grasp (cycle {cycle})')

        if not pick_success:
            self.fail('Grasp retries exhausted')
            return 1

        self.enter(MissionState.TRANSPORT_POSE_CARRY)
        if not self.mgr.move_joints('arm', ARM_JOINTS, TRANSPORT_POSE):
            self.fail('Failed to move loaded arm to transport pose')
            return 1
        if not self.mgr.backup_by_odom(0.35):
            self.fail('Could not back clear of pickup station')
            return 1
        if not self.set_collision_monitor(True):
            self.fail('Collision monitor unavailable for transit to Drop-off')
            return 1

        self.enter(MissionState.NAVIGATE_TO_DROPOFF)
        self.log('Transporting cargo to Drop-off')
        if not self._navigate('dropoff_approach', check_cargo=True):
            self.fail('Navigation to Drop-off failed or cargo lost')
            return 1

        if not self.set_collision_monitor(False):
            self.fail('Could not switch collision monitor to drop-off docking mode')
            return 1
        place_ok = self._place_and_verify()
        if not self.set_collision_monitor(True):
            self.fail('Collision monitor unavailable for return transit')
            return 1
        if not place_ok:
            self.fail('Drop-off alignment or placement failed')
            return 1

        self.enter(MissionState.RETURN_HOME)
        self.log('Returning Home')
        if not self._navigate('home'):
            self.fail('Return to Home failed')
            return 1

        self.mgr.stop_base()
        self.enter(MissionState.MISSION_COMPLETE)
        self.log('Mission completed successfully')
        return 0

    def shutdown(self):
        self.mgr.stop_base()
        self.set_collision_monitor(True)
        self.nav.destroy_node()
        self.mgr.destroy_node()


def main():
    rclpy.init()
    coordinator = AutonomousMissionCoordinator()
    rc = 1
    try:
        rc = coordinator.run()
    finally:
        coordinator.shutdown()
        rclpy.shutdown()
    raise SystemExit(rc)


if __name__ == '__main__':
    main()
