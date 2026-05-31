#!/usr/bin/env python3
"""
SECTION 2: Surface Coverage Path Planning
==========================================
  COUNTERTOP -> RASTER (back-and-forth rows), tool pointing DOWN
  MIRROR     -> SPIRAL (rectangular spiral inward), tool facing the mirror

Scene matches Section 1 (spec dimensions, same positions):
  counter 120x60 cm on the left, mirror 90x60 cm on the right.

For each path: generate waypoints (respecting tool size, overlap,
keep-out margin) -> IK to joints (seeded for smoothness) ->
time-parameterize -> metrics -> matplotlib plot -> RViz markers.
"""

import rclpy
from rclpy.node import Node
import numpy as np
import csv
import os
import time

from geometry_msgs.msg import PoseStamped, Point
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import PositionIKRequest, RobotState, MoveItErrorCodes
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA

import matplotlib.pyplot as plt
import matplotlib.patches as patches


class CoveragePlanner(Node):

    def __init__(self):
        super().__init__('coverage_planner')
        self.get_logger().info("=== Coverage Planner Starting ===")

        # ============ PARAMETERS (configurable) ============
        self.tool_w = 0.100              # 100 mm pad width
        self.tool_h = 0.050              # 50 mm pad height
        self.overlap = 0.15              # 10-20% -> 15%
        self.row_spacing = self.tool_w * (1.0 - self.overlap)  # 0.085 m
        self.margin = 0.015              # 15 mm keep-out
        self.counter_speed = 0.20        # m/s (0.15-0.25)
        self.mirror_speed = 0.15         # m/s (0.10-0.20)

        # ---- Counter (120x60 cm) on the LEFT, wiped from above ----
        # Wipe the reachable portion (from Section 1: x 0.30-0.80, y -0.55..0.0)
        self.counter = {
            'x_min': 0.32, 'x_max': 0.78,
            'y_min': -0.50, 'y_max': -0.02,
            'z': 0.08,                   # wipe height above counter top (z=0)
        }
        # ---- Mirror (90x60 cm) on the RIGHT, wiped from the side ----
        # Mirror panel faces -y; we sweep over x (depth) and z (height).
        # x is the position along the panel, fixed_y is the panel plane.
        self.mirror = {
            'fixed_y': 0.27,             # just in front of mirror face (y=0.28)
            'x_min': 0.30, 'x_max': 0.60,
            'z_min': 0.20, 'z_max': 0.70,
        }

        self.results_dir = os.path.join(
            os.path.expanduser("~"), "griffin_wiping_results")
        os.makedirs(self.results_dir, exist_ok=True)

        self.joint_names = [
            "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
            "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]

        # ============ ROS INTERFACES ============
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self.current_joint_state = None
        self.create_subscription(
            JointState, '/joint_states', self._joint_cb, 10)
        self.marker_pub = self.create_publisher(
            MarkerArray, '/coverage_markers', 10)
        self._markers = None

        self.get_logger().info("Waiting for /compute_ik...")
        self.ik_client.wait_for_service(timeout_sec=15.0)
        self.get_logger().info("Connected to /compute_ik.")

        start = self.get_clock().now().nanoseconds / 1e9
        while self.current_joint_state is None:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.get_clock().now().nanoseconds / 1e9 - start > 10.0:
                self.get_logger().warn("No joint states - using zeros")
                break
        time.sleep(1.0)

        # ============ RUN BOTH STRATEGIES ============
        raster_wps = self.generate_raster()
        self.process_path(raster_wps, "counter_raster",
                          self.counter_speed, surface="counter")

        spiral_wps = self.generate_spiral()
        self.process_path(spiral_wps, "mirror_spiral",
                          self.mirror_speed, surface="mirror")

        self.publish_markers(raster_wps, spiral_wps)
        self.get_logger().info("=== Section 2 Complete! ===")

    def _joint_cb(self, msg):
        self.current_joint_state = msg

    # ======================================================
    # RASTER (counter, top-down)
    # ======================================================
    def generate_raster(self):
        self.get_logger().info("Generating raster path (counter)...")
        c = self.counter
        x0, x1 = c['x_min'] + self.margin, c['x_max'] - self.margin
        y0, y1 = c['y_min'] + self.margin, c['y_max'] - self.margin

        waypoints = []
        y_rows = np.arange(y0, y1 + 1e-6, self.row_spacing)
        left_to_right = True
        row_step = 0.03

        for y in y_rows:
            xs = np.arange(x0, x1 + 1e-6, row_step)
            if not left_to_right:
                xs = xs[::-1]
            for x in xs:
                waypoints.append((x, y, c['z']))
            left_to_right = not left_to_right

        self.get_logger().info(
            f"Raster: {len(y_rows)} rows, {len(waypoints)} waypoints")
        return waypoints

    # ======================================================
    # SPIRAL (mirror, vertical panel facing -y)
    # Sweep over x (depth) and z (height); y fixed at panel plane.
    # ======================================================
    def generate_spiral(self):
        self.get_logger().info("Generating spiral path (mirror)...")
        m = self.mirror
        y = m['fixed_y']
        x0, x1 = m['x_min'] + self.margin, m['x_max'] - self.margin
        z0, z1 = m['z_min'] + self.margin, m['z_max'] - self.margin

        waypoints = []
        step = self.row_spacing
        pt_step = 0.03

        while x0 < x1 and z0 < z1:
            for x in np.arange(x0, x1 + 1e-6, pt_step):
                waypoints.append((min(x, x1), y, z0))
            for z in np.arange(z0, z1 + 1e-6, pt_step):
                waypoints.append((x1, y, min(z, z1)))
            for x in np.arange(x1, x0 - 1e-6, -pt_step):
                waypoints.append((max(x, x0), y, z1))
            for z in np.arange(z1, z0 - 1e-6, -pt_step):
                waypoints.append((x0, y, max(z, z0)))
            x0 += step
            x1 -= step
            z0 += step
            z1 -= step

        clean = [waypoints[0]] if waypoints else []
        for p in waypoints[1:]:
            if np.linalg.norm(np.array(p) - np.array(clean[-1])) > 1e-4:
                clean.append(p)

        self.get_logger().info(f"Spiral: {len(clean)} waypoints")
        return clean

    # ======================================================
    # PROCESS A PATH
    # ======================================================
    def process_path(self, waypoints, name, speed, surface):
        self.get_logger().info(f"Processing '{name}' ({len(waypoints)} wps)...")

        traj = JointTrajectory()
        traj.joint_names = self.joint_names

        cumulative_t = 0.0
        prev = None
        solved = 0
        last_joints = None

        for (x, y, z) in waypoints:
            joints = self.solve_ik(x, y, z, surface, seed=last_joints)
            if joints is None:
                continue
            solved += 1
            last_joints = joints
            if prev is not None:
                dist = np.linalg.norm(
                    np.array([x, y, z]) - np.array(prev))
                cumulative_t += dist / speed
            prev = (x, y, z)

            pt = JointTrajectoryPoint()
            pt.positions = list(joints)
            sec = int(cumulative_t)
            nsec = int((cumulative_t - sec) * 1e9)
            pt.time_from_start = Duration(sec=sec, nanosec=nsec)
            traj.points.append(pt)

        path_len = self.path_length(waypoints)
        exec_time = path_len / speed
        coverage = self.coverage_pct(waypoints, surface)

        self.get_logger().info(
            f"[{name}] solved {solved}/{len(waypoints)} | "
            f"coverage={coverage:.1f}% | length={path_len:.2f}m | "
            f"time={exec_time:.1f}s")

        traj_path = os.path.join(self.results_dir, f"{name}_trajectory.txt")
        with open(traj_path, 'w') as f:
            f.write(f"# {name} joint trajectory\n")
            f.write(f"# joints: {self.joint_names}\n")
            f.write(f"# coverage={coverage:.1f}% length={path_len:.2f}m "
                    f"time={exec_time:.1f}s\n")
            for i, p in enumerate(traj.points):
                t = p.time_from_start.sec + p.time_from_start.nanosec*1e-9
                deg = [f"{np.degrees(a):.1f}" for a in p.positions]
                f.write(f"{i:4d}  t={t:7.2f}s  {deg}\n")
        self.get_logger().info(f"Trajectory saved: {traj_path}")

        metrics_path = os.path.join(self.results_dir, f"{name}_metrics.csv")
        with open(metrics_path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(["strategy", "waypoints", "solved",
                        "coverage_pct", "path_length_m", "exec_time_s"])
            w.writerow([name, len(waypoints), solved,
                        f"{coverage:.1f}", f"{path_len:.2f}",
                        f"{exec_time:.1f}"])

        self.plot_path(waypoints, name, surface, coverage,
                       path_len, exec_time)

    def solve_ik(self, x, y, z, surface, seed=None):
        req = GetPositionIK.Request()
        ik = PositionIKRequest()
        ik.group_name = "ur_manipulator"
        ik.ik_link_name = "tool0"

        rs = RobotState()
        if seed is not None:
            js = JointState()
            js.name = self.joint_names
            js.position = list(seed)
            rs.joint_state = js
        elif self.current_joint_state is not None:
            rs.joint_state = self.current_joint_state
        ik.robot_state = rs

        pose = PoseStamped()
        pose.header.frame_id = "world"
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        if surface == "counter":
            # tool points DOWN
            pose.pose.orientation.x = 1.0
            pose.pose.orientation.y = 0.0
            pose.pose.orientation.z = 0.0
            pose.pose.orientation.w = 0.0
        else:
            # mirror on the right: tool faces +y (into the panel)
            pose.pose.orientation.x = 0.5
            pose.pose.orientation.y = 0.5
            pose.pose.orientation.z = 0.5
            pose.pose.orientation.w = 0.5
        ik.pose_stamped = pose
        ik.timeout.sec = 0
        ik.timeout.nanosec = 500_000_000
        ik.avoid_collisions = False
        req.ik_request = ik

        future = self.ik_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.5)
        if future.done():
            res = future.result()
            if res.error_code.val == MoveItErrorCodes.SUCCESS:
                return res.solution.joint_state.position
        return None

    # ======================================================
    # METRICS
    # ======================================================
    def path_length(self, wps):
        total = 0.0
        for i in range(1, len(wps)):
            total += np.linalg.norm(
                np.array(wps[i]) - np.array(wps[i-1]))
        return total

    def coverage_pct(self, wps, surface):
        path_len = self.path_length(wps)
        swept = path_len * self.tool_w
        if surface == "counter":
            c = self.counter
            area = ((c['x_max'] - c['x_min'] - 2*self.margin) *
                    (c['y_max'] - c['y_min'] - 2*self.margin))
        else:
            m = self.mirror
            area = ((m['x_max'] - m['x_min'] - 2*self.margin) *
                    (m['z_max'] - m['z_min'] - 2*self.margin))
        return min(100.0, 100.0 * swept / area)

    # ======================================================
    # PLOT
    # ======================================================
    def plot_path(self, wps, name, surface, coverage, path_len, exec_time):
        fig, ax = plt.subplots(figsize=(10, 7))

        if surface == "counter":
            a = [w[0] for w in wps]
            b = [w[1] for w in wps]
            ax.set_xlabel("X (m) - in front of robot")
            ax.set_ylabel("Y (m) - left/right")
            c = self.counter
            ax.add_patch(patches.Rectangle(
                (c['x_min'], c['y_min']),
                c['x_max']-c['x_min'], c['y_max']-c['y_min'],
                fill=False, edgecolor='gray', linewidth=2))
            ax.add_patch(patches.Circle(
                (0.45, -0.10), 0.045, fill=True, alpha=0.4, color='orange'))
            ax.annotate("Faucet", xy=(0.45, -0.04),
                        color='darkorange', ha='center')
            title_view = "(top-down view)"
        else:
            a = [w[0] for w in wps]   # x = depth along panel
            b = [w[2] for w in wps]   # z = height
            ax.set_xlabel("X (m) - depth along mirror")
            ax.set_ylabel("Z (m) - height")
            m = self.mirror
            ax.add_patch(patches.Rectangle(
                (m['x_min'], m['z_min']),
                m['x_max']-m['x_min'], m['z_max']-m['z_min'],
                fill=False, edgecolor='gray', linewidth=2))
            title_view = "(mirror face view)"

        ax.plot(a, b, '-', color='tab:blue', linewidth=1.0, alpha=0.7)
        ax.plot(a, b, '.', color='tab:blue', markersize=3)
        ax.plot(a[0], b[0], 'go', markersize=10, label='Start')
        ax.plot(a[-1], b[-1], 'rs', markersize=10, label='End')
        ax.legend()
        ax.set_aspect('equal')
        ax.set_title(
            f"{name} {title_view}\n"
            f"coverage={coverage:.0f}%  length={path_len:.2f}m  "
            f"time={exec_time:.0f}s")

        path = os.path.join(self.results_dir, f"{name}_path.png")
        plt.savefig(path, dpi=150, bbox_inches='tight')
        self.get_logger().info(f"Plot saved: {path}")
        plt.show()

    # ======================================================
    # RVIZ MARKERS
    # ======================================================
    def publish_markers(self, raster, spiral):
        arr = MarkerArray()

        def make_line(wps, mid, rgba):
            mk = Marker()
            mk.header.frame_id = "world"
            mk.ns = "coverage"
            mk.id = mid
            mk.type = Marker.LINE_STRIP
            mk.action = Marker.ADD
            mk.scale.x = 0.005
            mk.color = rgba
            mk.pose.orientation.w = 1.0
            for (x, y, z) in wps:
                p = Point()
                p.x, p.y, p.z = float(x), float(y), float(z)
                mk.points.append(p)
            return mk

        arr.markers.append(make_line(
            raster, 0, ColorRGBA(r=0.0, g=0.4, b=1.0, a=1.0)))   # blue
        arr.markers.append(make_line(
            spiral, 1, ColorRGBA(r=0.0, g=0.8, b=0.2, a=1.0)))   # green

        self._markers = arr
        self.create_timer(1.0, self._republish_markers)
        self.get_logger().info(
            "Publishing markers on /coverage_markers every 1s. "
            "In RViz: Add -> MarkerArray -> topic /coverage_markers")

    def _republish_markers(self):
        if self._markers is None:
            return
        for mk in self._markers.markers:
            mk.header.stamp = self.get_clock().now().to_msg()
        self.marker_pub.publish(self._markers)


def main(args=None):
    rclpy.init(args=args)
    node = CoveragePlanner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()