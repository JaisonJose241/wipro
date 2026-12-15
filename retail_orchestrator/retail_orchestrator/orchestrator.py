"""Orchestrator: receives orders on /order and executes pick-and-place.

Part A: motion helpers (go_home, go_joints, go_to_pose, go_above_tote, suction, planning scene)
        are thin clients of motion_server (actions move_to_joints / move_to_pose,
        services suction / scene_item).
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
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from std_msgs.msg import String
from geometry_msgs.msg import Pose
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from retail_interfaces.action import MoveToJoints, MoveToPose
from retail_interfaces.msg import Order, OrderStatus
from retail_interfaces.srv import DetectItems, SceneItem, Suction


class Orchestrator(Node):
    def __init__(self):
        super().__init__('orchestrator')

        # ---- parameters (from orchestrator.yaml) ----
        p = self.declare_parameter
        self.upper_rack_min_z = p('upper_rack_min_z', 0.56).value
        self.grasp_quat = list(p('grasp_orientation', [0.0, 0.7071, 0.0, 0.7071]).value)
        self.pregrasp_distance = p('pregrasp_distance', 0.12).value
        self.standoff = p('standoff', 0.05).value
        self.retreat_distance = p('retreat_distance', 0.12).value
        self.min_height_above_item_base = p('min_height_above_item_base', 0.05).value
        self.cartesian_approach = p('cartesian_approach', True).value
        self.detect_timeout = p('detect_timeout', 5.0).value
        self.run_motion_test = p('run_motion_test', False).value
        self.motion_timeout = p('motion_timeout', 120.0).value   # seconds per motion request

        self.cb_group = ReentrantCallbackGroup()

        # ---- ROS interfaces ----
        self.create_subscription(Order, 'order', self.on_order, 10, callback_group=self.cb_group)
        self.status_pub = self.create_publisher(OrderStatus, 'order_status', 10)
        self.picked_pub = self.create_publisher(String, 'item_picked', 10)
        self.detect_client = self.create_client(DetectItems, 'detect_items', callback_group=self.cb_group)
        # motion_server
        self.joints_client = ActionClient(self, MoveToJoints, 'move_to_joints', callback_group=self.cb_group)
        self.pose_client = ActionClient(self, MoveToPose, 'move_to_pose', callback_group=self.cb_group)
        self.suction_client = self.create_client(Suction, 'suction', callback_group=self.cb_group)
        self.scene_client = self.create_client(SceneItem, 'scene_item', callback_group=self.cb_group)

        # ---- order queue, processed by a worker thread ----
        self.orders = queue.Queue()
        self.busy = False

        self.home_on_start = p('home_on_start', True).value

        self.get_logger().info('Orchestrator ready. Waiting for orders on /order')

    # ==================================================================
    # Part A: motion helpers (each returns True on success)
    # ==================================================================
    def _wait_future(self, future, timeout):
        start = time.time()
        while not future.done():
            if time.time() - start > timeout:
                return None
            time.sleep(0.02)
        return future.result()

    def _send(self, client, goal, label):
        """Send an action goal to motion_server and wait for the result."""
        if not client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error(f'{label}: motion_server not available')
            return False
        handle = self._wait_future(client.send_goal_async(goal), 10.0)
        if handle is None or not handle.accepted:
            self.get_logger().error(f'{label}: goal rejected')
            return False
        res = self._wait_future(handle.get_result_async(), self.motion_timeout)
        if res is None:
            handle.cancel_goal_async()
            self.get_logger().error(f'{label}: timed out')
            return False
        if not res.result.success:
            self.get_logger().error(f'{label}: {res.result.message}')
        return res.result.success

    def _call(self, client, request, label, timeout=10.0):
        if not client.wait_for_service(timeout_sec=timeout):
            self.get_logger().error(f'{label}: motion_server not available')
            return False
        res = self._wait_future(client.call_async(request), timeout)
        return res is not None and res.success

    def go_home(self):
        return self._send(self.joints_client, MoveToJoints.Goal(named='home'), 'HOME')

    def go_to_pose(self, position, quat_xyzw, cartesian=False, label='pose', retries=2, drop_radius=0.005):
        goal = MoveToPose.Goal(cartesian=cartesian, tolerance=drop_radius, label=label, retries=retries)
        goal.pose = Pose()
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = [float(v) for v in position]
        (goal.pose.orientation.x, goal.pose.orientation.y,
         goal.pose.orientation.z, goal.pose.orientation.w) = [float(v) for v in quat_xyzw]
        return self._send(self.pose_client, goal, label)

    def go_joints(self, joints, label, retries=2):
        goal = MoveToJoints.Goal(joints=[float(j) for j in joints], label=label, retries=retries)
        return self._send(self.joints_client, goal, label)

    def go_above_tote(self):
        return self._send(self.joints_client, MoveToJoints.Goal(named='above_tote'), 'ABOVE_TOTE')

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
        time.sleep(2.0)                     # let motion_server come up (it releases the items)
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
        self._call(self.suction_client, Suction.Request(item=name, on=True), 'SUCTION ON')

    def suction_off(self, name):
        self._call(self.suction_client, Suction.Request(item=name, on=False), 'SUCTION OFF')

    # ---- picked item in the MoveIt planning scene (shows in RViz, used for planning) ----
    def attach_item(self, name, item):
        req = SceneItem.Request(item=name, attach=True)
        req.position, req.size = item.pose.pose.position, item.size
        self._call(self.scene_client, req, 'ATTACH')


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