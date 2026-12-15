"""Adds the static world (shelf, table, tote, floor) to MoveIt's planning scene.

Sizes and positions match retail_bringup/worlds/retail_world.sdf.
The UR5e is spawned at the world origin, so world coordinates = base_link coordinates.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive

# id: ((x, y, z) centre, (size_x, size_y, size_z))
BOXES = {
    # shelf
    'shelf_side_left':  ((0.55,  0.41, 0.46), (0.30, 0.02, 0.92)),
    'shelf_side_right': ((0.55, -0.41, 0.46), (0.30, 0.02, 0.92)),
    'shelf_back':       ((0.71,  0.00, 0.46), (0.02, 0.84, 0.92)),
    'shelf_board_1':    ((0.55,  0.00, 0.21), (0.30, 0.80, 0.02)),
    'shelf_board_2':    ((0.55,  0.00, 0.56), (0.30, 0.80, 0.02)),
    'shelf_top':        ((0.55,  0.00, 0.91), (0.30, 0.80, 0.02)),
    # place table
    'table_top':        ((0.00,  0.60, 0.29), (0.45, 0.45, 0.02)),
    'table_leg':        ((0.00,  0.60, 0.14), (0.08, 0.08, 0.28)),
    # tote
    'tote_bottom':      ((0.000, 0.600, 0.305), (0.36, 0.30, 0.01)),
    'tote_wall_px':     ((0.175, 0.600, 0.360), (0.01, 0.30, 0.12)),
    'tote_wall_nx':     ((-0.175, 0.600, 0.360), (0.01, 0.30, 0.12)),
    'tote_wall_py':     ((0.000, 0.745, 0.360), (0.36, 0.01, 0.12)),
    'tote_wall_ny':     ((0.000, 0.455, 0.360), (0.36, 0.01, 0.12)),
    # floor, slightly below z=0 so it does not touch the robot base
    'floor':            ((0.00,  0.00, -0.02), (2.00, 2.00, 0.02)),
    # 'camera_pole':      ((-0.3, 0.77, 0.33), (0.05, 0.05, 0.66)),
}


class ScenePublisher(Node):
    def __init__(self):
        super().__init__('scene_publisher')
        self.declare_parameter('frame_id', 'base_link')
        self.frame_id = self.get_parameter('frame_id').value
        self.client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')

    def make_box(self, obj_id, centre, size):
        obj = CollisionObject()
        obj.header.frame_id = self.frame_id
        obj.id = obj_id
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.BOX
        prim.dimensions = list(size)
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = centre
        pose.orientation.w = 1.0
        obj.primitives.append(prim)
        obj.primitive_poses.append(pose)
        obj.operation = CollisionObject.ADD
        return obj

    def run(self):
        self.get_logger().info('Waiting for /apply_planning_scene (move_group)...')
        while not self.client.wait_for_service(timeout_sec=2.0):
            self.get_logger().info('...still waiting for move_group')

        scene = PlanningScene()
        scene.is_diff = True
        for obj_id, (centre, size) in BOXES.items():
            scene.world.collision_objects.append(self.make_box(obj_id, centre, size))

        req = ApplyPlanningScene.Request()
        req.scene = scene
        future = self.client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if future.result() is not None and future.result().success:
            self.get_logger().info(f'Added {len(BOXES)} collision objects to the planning scene')
        else:
            self.get_logger().error('Failed to apply planning scene')


def main():
    rclpy.init()
    node = ScenePublisher()
    node.run()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()