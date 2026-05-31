#!/usr/bin/env python3
"""
SECTION 1 - TASK 2: Surface-Aligned IK Service
================================================
Advertises '/solve_surface_ik'. For a target pose it:
  1. Checks SURFACE ALIGNMENT (tool normal vs surface normal, +-tol)
  2. Calls MoveIt IK to check REACHABILITY
  3. REJECTS if not aligned OR not reachable; else returns joints.

IMPORTANT ROS2 DETAIL:
  Calling one service from inside another service's callback causes a
  DEADLOCK with a single-threaded executor (the node is busy handling
  the incoming call and cannot spin to receive the outgoing reply).
  Fix: put the IK client in a SEPARATE callback group and run the node
  with a MultiThreadedExecutor so the two calls run on different threads.
"""

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
import numpy as np

from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import PositionIKRequest, RobotState, MoveItErrorCodes
from sensor_msgs.msg import JointState


class SurfaceIKService(Node):

    def __init__(self):
        super().__init__('surface_ik_service')
        self.get_logger().info("=== Surface-Aligned IK Service Starting ===")

        self.declare_parameter('alignment_tolerance_deg', 10.0)
        self.declare_parameter('surface_normal', [0.0, 0.0, 1.0])
        self.tol_deg = self.get_parameter('alignment_tolerance_deg').value
        self.surface_normal = np.array(
            self.get_parameter('surface_normal').value, dtype=float)
        self.surface_normal /= np.linalg.norm(self.surface_normal)

        # Separate callback groups so the outgoing IK call does not
        # deadlock with the incoming service callback.
        self.client_cb_group = MutuallyExclusiveCallbackGroup()
        self.service_cb_group = MutuallyExclusiveCallbackGroup()

        self.ik_client = self.create_client(
            GetPositionIK, '/compute_ik',
            callback_group=self.client_cb_group)
        self.get_logger().info("Waiting for MoveIt /compute_ik...")
        self.ik_client.wait_for_service(timeout_sec=15.0)
        self.get_logger().info("Connected to /compute_ik.")

        self.current_joint_state = None
        self.create_subscription(
            JointState, '/joint_states', self._joint_cb, 10)

        self.srv = self.create_service(
            GetPositionIK, '/solve_surface_ik',
            self.handle_request,
            callback_group=self.service_cb_group)

        self.get_logger().info(
            "Service '/solve_surface_ik' is ready. "
            f"Alignment tolerance: +-{self.tol_deg} deg")

    def _joint_cb(self, msg):
        self.current_joint_state = msg

    def handle_request(self, request, response):
        pose_stamped = request.ik_request.pose_stamped

        aligned, angle = self._check_surface_alignment(pose_stamped)
        if not aligned:
            self.get_logger().warn(
                f"REJECTED: tool off surface-normal by {angle:.1f} deg "
                f"(limit {self.tol_deg} deg)")
            response.error_code.val = MoveItErrorCodes.PLANNING_FAILED
            return response

        joints = self._call_moveit_ik(pose_stamped, request)
        if joints is None:
            self.get_logger().warn("REJECTED: no IK solution (unreachable)")
            response.error_code.val = MoveItErrorCodes.NO_IK_SOLUTION
            return response

        solution = RobotState()
        solution.joint_state = joints
        response.solution = solution
        response.error_code.val = MoveItErrorCodes.SUCCESS
        self.get_logger().info("ACCEPTED: surface-aligned + reachable.")
        return response

    def _check_surface_alignment(self, pose_stamped):
        q = pose_stamped.pose.orientation
        tool_dir = self._quat_rotate_z(q.x, q.y, q.z, q.w)
        target = -self.surface_normal
        cos_angle = np.clip(np.dot(tool_dir, target), -1.0, 1.0)
        angle_deg = np.degrees(np.arccos(cos_angle))
        return (angle_deg <= self.tol_deg, angle_deg)

    def _quat_rotate_z(self, x, y, z, w):
        vx = 2.0 * (x * z + w * y)
        vy = 2.0 * (y * z - w * x)
        vz = 1.0 - 2.0 * (x * x + y * y)
        v = np.array([vx, vy, vz])
        return v / np.linalg.norm(v)

    def _call_moveit_ik(self, pose_stamped, original_request):
        req = GetPositionIK.Request()
        ik = original_request.ik_request
        if not ik.group_name:
            ik.group_name = "ur_manipulator"
        if not ik.ik_link_name:
            ik.ik_link_name = "tool0"
        ik.robot_state = RobotState()       # empty seed -> random restarts
        ik.pose_stamped = pose_stamped
        ik.timeout.sec = 2
        ik.timeout.nanosec = 0
        ik.avoid_collisions = True
        req.ik_request = ik

        # Because we are in a separate callback group + multithreaded
        # executor, this synchronous call no longer deadlocks.
        future = self.ik_client.call_async(req)

        # Wait for the result without blocking the executor thread.
        import time
        start = time.time()
        while not future.done() and time.time() - start < 4.0:
            time.sleep(0.01)

        if future.done():
            res = future.result()
            self.get_logger().info(
                f"MoveIt /compute_ik returned error_code={res.error_code.val}")
            if res.error_code.val == MoveItErrorCodes.SUCCESS:
                return res.solution.joint_state
        else:
            self.get_logger().warn("MoveIt /compute_ik call did not complete")
        return None


def main(args=None):
    rclpy.init(args=args)
    node = SurfaceIKService()
    # MultiThreadedExecutor lets the incoming service callback and the
    # outgoing IK client run on different threads (no deadlock).
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()