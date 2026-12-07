#!/usr/bin/env python3
"""Add the boxes of a planning-space YAML file to MoveIt's planning scene, then exit.

  load_planning_space.py <file.yaml>

Waits for move_group's apply_planning_scene service. Running it again replaces boxes with the same name.
allowed_contacts pairs (e.g. the table and the base standing on it) are added to the allowed-collision matrix.
A diff that carries a matrix replaces the whole matrix, so the current one is read first and extended.
"""
import sys

import rclpy
import yaml
from geometry_msgs.msg import Pose
from moveit_msgs.msg import AllowedCollisionEntry, CollisionObject, PlanningScene, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from shape_msgs.msg import SolidPrimitive


def main():
    rclpy.init(args=sys.argv)
    args = rclpy.utilities.remove_ros_args(sys.argv)
    node = rclpy.create_node('load_planning_space')
    with open(args[1]) as f:
        cfg = yaml.safe_load(f)

    scene = PlanningScene(is_diff=True)
    for box in cfg.get('boxes', []):
        obj = CollisionObject(id=box['name'], operation=CollisionObject.ADD)
        obj.header.frame_id = cfg.get('frame', 'base_link')
        obj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in box['size']]))
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = (float(v) for v in box['position'])
        pose.orientation.w = 1.0
        obj.primitive_poses.append(pose)
        scene.world.collision_objects.append(obj)

    client = node.create_client(ApplyPlanningScene, 'apply_planning_scene')
    node.get_logger().info('waiting for move_group (apply_planning_scene)')
    while not client.wait_for_service(timeout_sec=2.0):
        if not rclpy.ok():
            return
    pairs = cfg.get('allowed_contacts', [])
    if pairs:
        get = node.create_client(GetPlanningScene, 'get_planning_scene')
        get.wait_for_service()
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        f = get.call_async(req)
        rclpy.spin_until_future_complete(node, f, timeout_sec=10.0)
        acm = f.result().scene.allowed_collision_matrix
        for a, b in pairs:
            for name in (a, b):
                if name not in acm.entry_names:
                    acm.entry_names.append(name)
                    for e in acm.entry_values:
                        e.enabled.append(False)
                    acm.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(acm.entry_names)))
            i, j = acm.entry_names.index(a), acm.entry_names.index(b)
            acm.entry_values[i].enabled[j] = acm.entry_values[j].enabled[i] = True
        scene.allowed_collision_matrix = acm

    future = client.call_async(ApplyPlanningScene.Request(scene=scene))
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    ok = future.done() and future.result().success
    names = ', '.join(o.id for o in scene.world.collision_objects)
    if ok:
        node.get_logger().info(f'planning space loaded from {args[1]}: {names}')
    else:
        node.get_logger().error(f'move_group did not accept the planning space from {args[1]}')
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
