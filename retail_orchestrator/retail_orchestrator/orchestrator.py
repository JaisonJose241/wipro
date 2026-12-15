"""Orchestrator: receives orders on /order and executes pick-and-place.

Part A: motion helpers on top of pymoveit2 (go_home, go_joints, go_to_pose, go_above_tote).
Part B: order handling
    /order (Order) -> for each item: detect -> pre-grasp -> approach -> retreat
    -> above tote -> /item_picked ; progress on /order_status (OrderStatus).

Orders are processed one at a time in a worker thread. ROS callbacks run on a
multi-threaded executor in the background, so blocking motion calls are safe.
"""
import math
import queue
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from std_msgs.msg import Empty, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from pymoveit2 import MoveIt2
from retail_interfaces.msg import Order, OrderStatus
from retail_interfaces.srv import DetectItems


class Orchestrator(Node):
    def __init__(self):
        super().__init__('orchestrator')

        # ---- parameters (from orchestrator.yaml) ----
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
        self.upper_rack_min_z = p('upper_rack_min_z', 0.56).value
        self.upper_pregrasp_joints = list(p('upper_pregrasp_joints', [0.0] * 6).value)
        self.grasp_quat = list(p('grasp_orientation', [0.0, 0.7071, 0.0, 0.7071]).value)
        self.pregrasp_distance = p('pregrasp_distance', 0.12).value
        self.standoff = p('standoff', 0.05).value
        self.retreat_distance = p('retreat_distance', 0.12).value
        self.min_height_above_item_base = p('min_height_above_item_base', 0.05).value
        self.cartesian_approach = p('cartesian_approach', True).value
        self.detect_timeout = p('detect_timeout', 5.0).value
        self.run_motion_test = p('run_motion_test', False).value
        vel = p('velocity_scaling', 0.3).value
        acc = p('acceleration_scaling', 0.3).value
        planning_attempts = p('planning_attempts', 10).value
        planning_time = p('planning_time', 5.0).value

        self.cb_group = ReentrantCallbackGroup()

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

        # more planning effort (attribute names depend on the pymoveit2 version)
        for attr, val in (('num_planning_attempts', planning_attempts),
                          ('allowed_planning_time', planning_time)):
            if hasattr(self.moveit2, attr):
                setattr(self.moveit2, attr, val)
                self.get_logger().info(f'{attr} = {val}')

        # ---- ROS interfaces ----
        self.create_subscription(Order, 'order', self.on_order, 10, callback_group=self.cb_group)
        self.status_pub = self.create_publisher(OrderStatus, 'order_status', 10)
        self.picked_pub = self.create_publisher(String, 'item_picked', 10)
        self.detect_client = self.create_client(DetectItems, 'detect_items', callback_group=self.cb_group)

        # ---- order queue, processed by a worker thread ----
        self.orders = queue.Queue()
        self.busy = False

        # ---- simulated suction (Gazebo DetachableJoint via ros_gz_bridge) ----
        self.item_names = list(p('item_names', ['gift', 'chips', 'soap',
                                                 'can', 'chocolate']).value)
        self.suction_settle = p('suction_settle_time', 0.5).value
        self.home_on_start = p('home_on_start', True).value
        self.attach_pubs = {n: self.create_publisher(Empty, f'/retail/{n}/attach', 10)
                            for n in self.item_names}
        self.detach_pubs = {n: self.create_publisher(Empty, f'/retail/{n}/detach', 10)
                            for n in self.item_names}

        self.get_logger().info(
            f'Orchestrator ready (group={self.group_name}, ee={self.ee_link}, '
            f'velocity={vel}, acceleration={acc}). Waiting for orders on /order')

    # ==================================================================
    # Part A: motion helpers (each returns True on success)
    # ==================================================================
    def _wait(self, what):
        ok = self.moveit2.wait_until_executed()
        ok = ok is not False          # older pymoveit2 versions return None
        if ok:
            self.get_logger().info(f'{what}: done')
        else:
            self.get_logger().error(f'{what}: FAILED')
        return ok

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
            self.get_logger().warn(f'{label}: attempt {attempt} failed, retrying')
        return False

    def go_joints(self, joints, label, retries=2):
        """Joint-space goal: fixed final configuration, so the motion is short and repeatable."""
        self.get_logger().info(f'Moving to {label} (joint goal)')
        for attempt in range(1, retries + 2):
            self.moveit2.move_to_configuration(list(joints))
            if self._wait(label if attempt == 1 else f'{label} (attempt {attempt})'):
                return True
            self.get_logger().warn(f'{label}: attempt {attempt} failed, retrying')
        return False

    def go_above_tote(self):
        if self.use_transport_joints and not self.go_joints(self.transport_joints, 'TRANSPORT'):
            return False
        if self.use_tote_joints:
            return self.go_joints(self.above_tote_joints, 'ABOVE_TOTE')
        return self.go_to_pose(self.tote_pos, self.tote_quat, label='ABOVE_TOTE', drop_radius=0.08)

    def motion_test(self):
        self.get_logger().info('=== Motion test: home -> above tote -> home ===')
        for step in (self.go_home, self.go_above_tote, self.go_home):
            if not step():
                self.get_logger().error('Motion test stopped after a failure')
                return False
        self.get_logger().info('=== Motion test PASSED ===')
        return True

    # ==================================================================
    # Part B: order handling
    # ==================================================================
    def on_order(self, msg):
        items = list(msg.items)
        self.get_logger().info(f'Order {msg.order_id} received: items={items} text="{msg.text}"')
        if self.busy or not self.orders.empty():
            self.get_logger().info(f'Order {msg.order_id} queued (busy)')
        self.orders.put(msg)

    def publish_status(self, order_id, state, current='', completed=(), failed=(), message=''):
        s = OrderStatus()
        s.order_id = order_id
        s.state = state
        s.current_item = current
        s.completed_items = list(completed)
        s.failed_items = list(failed)
        s.message = message
        self.status_pub.publish(s)
        self.get_logger().info(f'[order {order_id}] {state} {current} {message}'.strip())

    def detect(self, names):
        """Call /detect_items. Returns {name: DetectedItem} for the items found."""
        if not self.detect_client.wait_for_service(timeout_sec=self.detect_timeout):
            self.get_logger().error('/detect_items service not available')
            return {}
        req = DetectItems.Request()
        req.names = list(names)
        future = self.detect_client.call_async(req)
        start = time.time()
        while not future.done():
            if time.time() - start > self.detect_timeout:
                self.get_logger().error('/detect_items timed out')
                return {}
            time.sleep(0.05)
        res = future.result()
        if not res.success:
            self.get_logger().warn(f'detect_items: {res.message}')
        return {item.name: item for item in res.items}

    def grasp_points(self, item):
        """Pre-grasp and grasp positions in front of the item's front face (-x side)."""
        c = item.pose.pose.position
        face_x = c.x - item.size.x / 2.0
        # keep the tool high enough above the shelf board for small items
        z = c.z + self.min_height_above_item_base
        pregrasp = [face_x - self.pregrasp_distance, c.y, c.z]
        grasp = [face_x - self.standoff, c.y, c.z]
        retreat = [face_x - self.retreat_distance, c.y, z]
        return pregrasp, grasp, retreat

    def pick_and_place(self, name):
        """Full sequence for one item. Returns (ok, reason)."""
        found = self.detect([name])
        if name not in found:
            return False, 'not detected'
        pregrasp, grasp, retreat = self.grasp_points(found[name])

        if not self.go_to_pose(pregrasp, self.grasp_quat, label=f'{name} PRE-GRASP'):
            return False, 'pre-grasp unreachable'
        if not self.go_to_pose(grasp, self.grasp_quat, cartesian=self.cartesian_approach,
                               label=f'{name} APPROACH'):
            return False, 'approach failed'
        self.suction_on(name)
        self.attach_item(name, found[name])        # item now moves with the tool in MoveIt
        if not self.go_to_pose(retreat, self.grasp_quat, cartesian=self.cartesian_approach,
                               label=f'{name} RETREAT'):
            self.suction_off(name)
            return False, 'retreat failed'
        if not self.go_above_tote():
            self.get_logger().warn('Direct path to tote failed; going via HOME')
            if not (self.go_home() and self.go_above_tote()):
                self.suction_off(name)
                return False, 'could not reach tote'
        self.suction_off(name)
        self.picked_pub.publish(String(data=name))
        return True, ''

    def process_order(self, order):
        oid = order.order_id
        items = list(order.items)
        if not items:
            msg = 'no items given (text orders are not supported yet)' if order.text else 'empty order'
            self.publish_status(oid, 'FAILED', message=msg)
            return

        completed, failed, reasons = [], [], []
        self.publish_status(oid, 'RECEIVED', message=f'{len(items)} item(s)')

        if not self.go_home():
            self.publish_status(oid, 'FAILED', message='could not reach home')
            return

        for name in items:
            self.publish_status(oid, 'PICKING', current=name, completed=completed, failed=failed)
            ok, reason = self.pick_and_place(name)
            if ok:
                completed.append(name)
                self.publish_status(oid, 'PLACING', current=name, completed=completed,
                                    failed=failed, message=f'{name} placed in tote')
            else:
                failed.append(name)
                reasons.append(f'{name}: {reason}')
                self.get_logger().warn(f'{name} failed ({reason}); continuing with next item')
                self.go_home()     # recover to a known pose before the next item

        self.go_home()
        state = 'DONE' if completed else 'FAILED'
        msg = 'all items placed' if not failed else '; '.join(reasons)
        self.publish_status(oid, state, completed=completed, failed=failed, message=msg)

    def worker(self):
        """Runs in its own thread: release items, go home, optional test, then orders."""
        time.sleep(2.0)                     # let MoveIt and bridge connections come up
        self.release_all()
        if self.home_on_start:
            self.get_logger().info('Startup: moving to HOME')
            self.go_home()
        if self.run_motion_test:
            self.motion_test()
        while rclpy.ok():
            try:
                order = self.orders.get(timeout=0.5)
            except queue.Empty:
                continue
            self.busy = True
            try:
                self.process_order(order)
            except Exception as e:          # keep the node alive on unexpected errors
                self.get_logger().error(f'Order {order.order_id} crashed: {e}')
                self.publish_status(order.order_id, 'FAILED', message=f'internal error: {e}')
            finally:
                self.busy = False

    def suction_on(self, name):
        if name in self.attach_pubs:
            self.attach_pubs[name].publish(Empty())
            self.get_logger().info(f'Suction ON  -> {name}')
            time.sleep(self.suction_settle)

    def suction_off(self, name):
        self.detach_item(name)
        if name in self.detach_pubs:
            self.detach_pubs[name].publish(Empty())
            self.get_logger().info(f'Suction OFF -> {name}')
            time.sleep(self.suction_settle)

    # ---- picked item in the MoveIt planning scene (shows in RViz, used for planning) ----
    def attach_item(self, name, item):
        c, s = item.pose.pose.position, item.size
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
        for _ in range(3):                       # repeat in case the bridge connects late
            for name in self.item_names:
                self.detach_pubs[name].publish(Empty())
            time.sleep(0.5)
        self.get_logger().info('Startup: all items released')


def main():
    rclpy.init()
    node = Orchestrator()

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    threading.Thread(target=node.worker, daemon=True).start()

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