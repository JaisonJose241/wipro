"""Motion server: everything that moves the arm or the (simulated) suction.

    action  move_to_joints (MoveToJoints)  named pose or joint goal
    action  move_to_pose   (MoveToPose)    tool0 pose in base_link
    service suction        (Suction)       Gazebo DetachableJoint attach / detach
    service scene_item     (SceneItem)     picked item in the MoveIt planning scene

One motion runs at a time. Parameters come from motion_server.yaml.
"""
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Empty

from pymoveit2 import MoveIt2
from retail_interfaces.action import MoveToJoints, MoveToPose
from retail_interfaces.srv import SceneItem, Suction


class MotionServer(Node):
    def __init__(self):
        super().__init__('motion_server')

        # ---- parameters (from motion_server.yaml) ----
        p = self.declare_parameter
        self.group_name = p('group_name', 'ur_manipulator').value
        self.base_link = p('base_link', 'base_link').value
        self.ee_link = p('end_effector_link', 'tool0').value
        self.joint_names = list(p('joint_names', [
            'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
            'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']).value)
        self.home_joints = list(p('home_joints', [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]).value)
        self.tote_pos = list(p('above_tote_position', [0.0, 0.55, 0.60]).value)
        self.tote_quat = list(p('above_tote_orientation', [1.0, 0.0, 0.0, 0.0]).value)
        self.use_tote_joints = p('use_tote_joints', False).value
        self.above_tote_joints = list(p('above_tote_joints', [0.0] * 6).value)
        self.use_transport_joints = p('use_transport_joints', False).value
        self.transport_joints = list(p('transport_joints', [0.0] * 6).value)
        self.upper_pregrasp_joints = list(p('upper_pregrasp_joints', [0.0] * 6).value)
        vel = p('velocity_scaling', 0.3).value
        acc = p('acceleration_scaling', 0.3).value
        planning_attempts = p('planning_attempts', 10).value
        planning_time = p('planning_time', 5.0).value
        self.item_names = list(p('item_names', ['gift', 'chips', 'soap',
                                                 'can', 'chocolate']).value)
        self.suction_settle = p('suction_settle_time', 0.5).value

        self.cb_group = ReentrantCallbackGroup()
        self.lock = threading.Lock()      # one motion at a time
        self.cancelled = False

        # ---- MoveIt via pymoveit2 ----
        self.moveit2 = MoveIt2(
            node=self,
            joint_names=self.joint_names,
            base_link_name=self.base_link,
            end_effector_name=self.ee_link,
            group_name=self.group_name,
            callback_group=self.cb_group,
        )
        self.moveit2.max_velocity = vel
        self.moveit2.max_acceleration = acc
        for attr, val in (('num_planning_attempts', planning_attempts),
                          ('allowed_planning_time', planning_time)):
            if hasattr(self.moveit2, attr):
                setattr(self.moveit2, attr, val)
                self.get_logger().info(f'{attr} = {val}')

        # ---- simulated suction (Gazebo DetachableJoint via ros_gz_bridge) ----
        self.attach_pubs = {n: self.create_publisher(Empty, f'/retail/{n}/attach', 10)
                            for n in self.item_names}
        self.detach_pubs = {n: self.create_publisher(Empty, f'/retail/{n}/detach', 10)
                            for n in self.item_names}

        # ---- ROS interfaces ----
        ActionServer(self, MoveToJoints, 'move_to_joints', self.on_joints,
                     cancel_callback=self.on_cancel, callback_group=self.cb_group)
        ActionServer(self, MoveToPose, 'move_to_pose', self.on_pose,
                     cancel_callback=self.on_cancel, callback_group=self.cb_group)
        self.create_service(Suction, 'suction', self.on_suction, callback_group=self.cb_group)
        self.create_service(SceneItem, 'scene_item', self.on_scene_item, callback_group=self.cb_group)

        self.get_logger().info(
            f'Motion server ready (group={self.group_name}, ee={self.ee_link}, '
            f'velocity={vel}, acceleration={acc})')

    # ==================================================================
    # action / service callbacks
    # ==================================================================
    def on_cancel(self, goal_handle):
        self.cancelled = True
        self.moveit2.cancel_execution()
        return CancelResponse.ACCEPT

    def _finish(self, goal_handle, ok, result):
        result.success = bool(ok)
        if goal_handle.is_cancel_requested:
            result.success, result.message = False, 'cancelled'
            goal_handle.canceled()
        elif ok:
            goal_handle.succeed()
        else:
            result.message = 'motion failed'
            goal_handle.abort()
        return result

    def on_joints(self, goal_handle):
        g = goal_handle.request
        with self.lock:
            self.cancelled = False
            if g.named:
                ok = self.go_named(g.named)
            else:
                ok = self.go_joints(g.joints, g.label or 'JOINTS', retries=g.retries)
        return self._finish(goal_handle, ok, MoveToJoints.Result())

    def on_pose(self, goal_handle):
        g = goal_handle.request
        pos = [g.pose.position.x, g.pose.position.y, g.pose.position.z]
        quat = [g.pose.orientation.x, g.pose.orientation.y,
                g.pose.orientation.z, g.pose.orientation.w]
        with self.lock:
            self.cancelled = False
            ok = self.go_to_pose(pos, quat, cartesian=g.cartesian, label=g.label or 'pose',
                                 retries=g.retries, drop_radius=g.tolerance or 0.005)
        return self._finish(goal_handle, ok, MoveToPose.Result())

    def on_suction(self, request, response):
        if request.item not in self.item_names:
            response.success, response.message = False, f'unknown item {request.item}'
            return response
        if request.on:
            self.suction_on(request.item)
        else:
            self.suction_off(request.item)
        response.success = True
        return response

    def on_scene_item(self, request, response):
        if request.attach:
            self.attach_item(request.item, request.position, request.size)
        else:
            self.detach_item(request.item)
        response.success = True
        return response

    # ==================================================================
    # motion helpers (each returns True on success)
    # ==================================================================
    def _wait(self, what):
        ok = self.moveit2.wait_until_executed()
        ok = ok is not False          # older pymoveit2 versions return None
        if ok:
            self.get_logger().info(f'{what}: done')
        else:
            self.get_logger().error(f'{what}: FAILED')
        return ok

    def go_named(self, name):
        if name == 'home':
            return self.go_home()
        if name == 'above_tote':
            return self.go_above_tote()
        joints = {'transport': self.transport_joints,
                  'upper_pregrasp': self.upper_pregrasp_joints}.get(name)
        if joints is None:
            self.get_logger().error(f'unknown named pose "{name}"')
            return False
        return self.go_joints(joints, name.upper())

    def go_home(self):
        self.get_logger().info('Moving to HOME')
        self.moveit2.move_to_configuration(self.home_joints)
        return self._wait('HOME')

    def go_to_pose(self, position, quat_xyzw, cartesian=False, label='pose', retries=2, drop_radius=0.005):
        self.get_logger().info(
            f'Moving to {label}: pos={[round(v, 3) for v in position]} cartesian={cartesian}')
        for attempt in range(1, retries + 2):
            use_cartesian = cartesian and attempt == 1     # straight line first, then normal planning
            self.moveit2.move_to_pose(
                position=list(position),
                quat_xyzw=list(quat_xyzw),
                frame_id=self.base_link,
                cartesian=use_cartesian,
                tolerance_position=drop_radius,
                tolerance_orientation=(0.05, 0.05, 0.5)
            )
            if self._wait(label if attempt == 1 else f'{label} (attempt {attempt})'):
                return True
            if self.cancelled:
                return False
            self.get_logger().warn(f'{label}: attempt {attempt} failed, retrying')
        return False

    def go_joints(self, joints, label, retries=2):
        """Joint-space goal: fixed final configuration, so the motion is short and repeatable."""
        self.get_logger().info(f'Moving to {label} (joint goal)')
        for attempt in range(1, retries + 2):
            self.moveit2.move_to_configuration(list(joints))
            if self._wait(label if attempt == 1 else f'{label} (attempt {attempt})'):
                return True
            if self.cancelled:
                return False
            self.get_logger().warn(f'{label}: attempt {attempt} failed, retrying')
        return False

    def go_above_tote(self):
        if self.use_transport_joints and not self.go_joints(self.transport_joints, 'TRANSPORT'):
            return False
        if self.use_tote_joints:
            return self.go_joints(self.above_tote_joints, 'ABOVE_TOTE')
        return self.go_to_pose(self.tote_pos, self.tote_quat, label='ABOVE_TOTE', drop_radius=0.08)

    # ==================================================================
    # suction and planning scene
    # ==================================================================
    def suction_on(self, name):
        self.attach_pubs[name].publish(Empty())
        self.get_logger().info(f'Suction ON  -> {name}')
        time.sleep(self.suction_settle)

    def suction_off(self, name):
        self.detach_item(name)
        self.detach_pubs[name].publish(Empty())
        self.get_logger().info(f'Suction OFF -> {name}')
        time.sleep(self.suction_settle)

    def attach_item(self, name, c, s):
        shrink = 0.9                                   # avoid starting in contact with the shelf board
        self.moveit2.add_collision_box(
            id=name,
            size=[s.x * shrink, s.y * shrink, s.z * shrink],
            position=[c.x, c.y, c.z + 0.005],          # lift 5 mm off the board
            quat_xyzw=[0.0, 0.0, 0.0, 1.0],
            frame_id=self.base_link,
        )
        time.sleep(0.2)
        self.moveit2.attach_collision_object(
            id=name,
            link_name=self.ee_link,                    # tool0
            touch_links=['tool0', 'wrist_3_link', 'suction_cup', 'suction_tcp', 'camera_link'],
        )

    def detach_item(self, name):
        self.moveit2.detach_collision_object(id=name)
        time.sleep(0.2)
        self.moveit2.remove_collision_object(id=name)

    def release_all(self):
        """Gazebo attaches every item when the robot spawns, so release them all at startup."""
        time.sleep(2.0)                          # let the bridge connections come up
        for _ in range(3):                       # repeat in case the bridge connects late
            for name in self.item_names:
                self.detach_pubs[name].publish(Empty())
            time.sleep(0.5)
        self.get_logger().info('Startup: all items released')


def main():
    rclpy.init()
    node = MotionServer()

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    threading.Thread(target=node.release_all, daemon=True).start()

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
