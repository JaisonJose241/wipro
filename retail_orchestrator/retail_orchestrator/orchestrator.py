"""Orchestrator - Part A: motion helpers on top of pymoveit2.

Loads poses and settings from config/orchestrator.yaml and provides
go_home(), go_to_pose() and go_above_tote(). With run_motion_test:=true it
runs home -> above tote -> home once at startup.
"""
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from pymoveit2 import MoveIt2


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
        self.grasp_quat = list(p('grasp_orientation', [0.0, 0.7071, 0.0, 0.7071]).value)
        self.pregrasp_distance = p('pregrasp_distance', 0.12).value
        self.standoff = p('standoff', 0.05).value
        self.retreat_distance = p('retreat_distance', 0.12).value
        self.cartesian_approach = p('cartesian_approach', True).value
        self.run_motion_test = p('run_motion_test', False).value
        vel = p('velocity_scaling', 0.3).value
        acc = p('acceleration_scaling', 0.3).value

        # ---- MoveIt via pymoveit2 ----
        self.cb_group = ReentrantCallbackGroup()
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

        self.get_logger().info(
            f'Orchestrator ready (group={self.group_name}, ee={self.ee_link}, '
            f'velocity={vel}, acceleration={acc})')

    # ------------------------------------------------------------------
    # motion helpers: each returns True on success, False on failure
    # ------------------------------------------------------------------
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

    def go_to_pose(self, position, quat_xyzw, cartesian=False, label='pose'):
        self.get_logger().info(
            f'Moving to {label}: pos={[round(v, 3) for v in position]} '
            f'quat={[round(v, 3) for v in quat_xyzw]} cartesian={cartesian}')
        self.moveit2.move_to_pose(
            position=list(position),
            quat_xyzw=list(quat_xyzw),
            frame_id=self.base_link,
            cartesian=cartesian,
        )
        return self._wait(label)

    def go_above_tote(self):
        return self.go_to_pose(self.tote_pos, self.tote_quat, label='ABOVE_TOTE')

    # ------------------------------------------------------------------
    def motion_test(self):
        self.get_logger().info('=== Motion test: home -> above tote -> home ===')
        steps = [self.go_home, self.go_above_tote, self.go_home]
        for step in steps:
            if not step():
                self.get_logger().error('Motion test stopped after a failure')
                return False
        self.get_logger().info('=== Motion test PASSED ===')
        return True


def main():
    print('orchestrator: starting', flush=True)
    rclpy.init()
    node = Orchestrator()
    print('orchestrator: node created', flush=True)

    # spin in a background thread so pymoveit2's blocking calls can be made here
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        time.sleep(2.0)                # let MoveIt connections come up
        if node.run_motion_test:
            node.motion_test()
        spin_thread.join()             # keep running (Part B adds order handling)
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()