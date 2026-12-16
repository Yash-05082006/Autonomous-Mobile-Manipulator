#!/usr/bin/env python3
"""Publish pickup/drop-off station collision geometry into MoveIt 2 planning scene."""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
from shape_msgs.msg import SolidPrimitive
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from tf2_ros import Buffer, TransformListener


class StationCollisionPublisher(Node):
    def __init__(self):
        super().__init__('station_collision_publisher')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.timer = self.create_timer(2.0, self._try_publish)
        self.published_map = False
        self.published_fallback = False

    def _make_box(self, obj_id, frame_id, x, y, z, op=CollisionObject.ADD):
        co = CollisionObject()
        co.id = obj_id
        co.header.frame_id = frame_id
        co.operation = op
        if op == CollisionObject.REMOVE:
            return co

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [0.60, 0.60, 0.35]

        pose = Pose()
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.position.z = float(z)
        pose.orientation.w = 1.0

        co.primitives.append(box)
        co.primitive_poses.append(pose)
        return co

    def _try_publish(self):
        if self.published_map or not self.client.service_is_ready():
            return

        scene = PlanningScene()
        scene.is_diff = True

        has_map = self.tf_buffer.can_transform('map', 'base_footprint', rclpy.time.Time())
        if has_map:
            if self.published_fallback:
                scene.world.collision_objects.append(
                    self._make_box('station_surface', 'base_footprint', 0.0, 0.0, 0.0, op=CollisionObject.REMOVE)
                )
            scene.world.collision_objects.append(
                self._make_box('pickup_station', 'map', 5.0, 1.5, 0.175)
            )
            scene.world.collision_objects.append(
                self._make_box('dropoff_station', 'map', 5.0, -1.5, 0.175)
            )
            mode = 'map (pickup_station, dropoff_station)'
            self.published_map = True
            self.timer.cancel()
        elif not self.published_fallback:
            scene.world.collision_objects.append(
                self._make_box('station_surface', 'base_footprint', 0.63, 0.0, 0.175)
            )
            mode = 'base_footprint (station_surface fallback)'
            self.published_fallback = True
        else:
            return

        req = ApplyPlanningScene.Request()
        req.scene = scene
        fut = self.client.call_async(req)
        fut.add_done_callback(lambda f: self._on_done(f, mode))

    def _on_done(self, fut, mode):
        res = fut.result()
        if res and res.success:
            self.get_logger().info(f'Added station collision geometry in {mode}')
        else:
            self.get_logger().warn('Failed to apply station collision geometry')


def main():
    rclpy.init()
    node = StationCollisionPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
