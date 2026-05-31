#!/usr/bin/env python3
"""
SECTION 1 (variant): Reachability heatmap built by calling OUR OWN
/solve_surface_ik service instead of MoveIt's /compute_ik directly.
Demonstrates that the IK service (Deliverable 1) is the validation
backend for the reachability map (Deliverable 2).

Scene uses the same spec dimensions and layout as ik_reachability.py:
counter 120x60 cm on the left, mirror 90x60 cm on the right.
"""

import rclpy
from rclpy.node import Node
import numpy as np
import csv
import time
import os
import matplotlib.pyplot as plt
import matplotlib.colors as mcolors
import matplotlib.patches as patches

from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import PositionIKRequest, MoveItErrorCodes
from geometry_msgs.msg import PoseStamped


# ============ SHARED SCENE (spec dimensions) ============
COUNTER_TOP_Z = 0.0
FAUCET_XY = (0.45, -0.10)


class ReachabilityViaService(Node):

    def __init__(self):
        super().__init__('reachability_via_service')
        self.get_logger().info("=== Reachability (via /solve_surface_ik) ===")

        self.faucet_radius = 0.045
        self.wipe_clearance = 0.08
        self.x_min, self.x_max = 0.25, 0.85
        self.y_min, self.y_max = -0.55, 0.05
        self.step = 0.02

        self.results_dir = os.path.join(
            os.path.expanduser("~"), "griffin_wiping_results")
        os.makedirs(self.results_dir, exist_ok=True)

        # Client to OUR service (not MoveIt's /compute_ik)
        self.ik_client = self.create_client(
            GetPositionIK, '/solve_surface_ik')
        self.get_logger().info("Waiting for /solve_surface_ik...")
        self.ik_client.wait_for_service(timeout_sec=15.0)
        self.get_logger().info("Connected to /solve_surface_ik.")

        self.run_sweep()

    def run_sweep(self):
        x_values = np.arange(self.x_min, self.x_max, self.step)
        y_values = np.arange(self.y_min, self.y_max, self.step)
        z_height = COUNTER_TOP_Z + self.wipe_clearance

        results = np.zeros((len(y_values), len(x_values)))
        csv_data = []
        total = len(x_values) * len(y_values)
        tested = 0

        for col, x in enumerate(x_values):
            for row, y in enumerate(y_values):
                ok = self.ask_service(x, y, z_height)
                results[row, col] = 1.0 if ok else 0.0
                csv_data.append([round(x, 3), round(y, 3),
                                  round(z_height, 3), 1 if ok else 0])
                tested += 1
                if tested % 25 == 0:
                    self.get_logger().info(
                        f"Progress: {tested}/{total} "
                        f"({100*tested/total:.0f}%)")

        csv_path = os.path.join(
            self.results_dir, "reachability_via_IKservice_heatmap.csv")
        with open(csv_path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(["x_m", "y_m", "z_m", "reachable"])
            w.writerows(csv_data)
        self.get_logger().info(f"CSV saved: {csv_path}")

        self.draw(results, x_values, y_values)

    def ask_service(self, x, y, z):
        """Call /solve_surface_ik for one pose; True if ACCEPTED."""
        req = GetPositionIK.Request()
        ik = PositionIKRequest()
        ik.group_name = "ur_manipulator"
        ik.ik_link_name = "tool0"

        pose = PoseStamped()
        pose.header.frame_id = "world"
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        # downward tool (surface-aligned for the flat counter)
        pose.pose.orientation.x = 1.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = 0.0
        pose.pose.orientation.w = 0.0
        ik.pose_stamped = pose
        req.ik_request = ik

        future = self.ik_client.call_async(req)
        start = time.time()
        while not future.done() and time.time() - start < 5.0:
            rclpy.spin_once(self, timeout_sec=0.05)

        if future.done():
            return future.result().error_code.val == MoveItErrorCodes.SUCCESS
        return False

    def draw(self, results, x_values, y_values):
        fig, ax = plt.subplots(figsize=(11, 9))
        cmap = mcolors.ListedColormap(["#c0392b", "#27ae60"])
        ax.imshow(results,
                  extent=[x_values[0], x_values[-1],
                          y_values[0], y_values[-1]],
                  origin='lower', cmap=cmap, vmin=0, vmax=1, aspect='auto')

        fx, fy = FAUCET_XY
        ax.add_patch(patches.Circle((fx, fy), self.faucet_radius,
                     fill=False, edgecolor='orange',
                     linestyle='--', linewidth=2))
        ax.annotate("Faucet", xy=(fx, fy + self.faucet_radius),
                    color='orange', ha='center')
        ax.annotate("Robot base\n(x=0, y=0)",
                    xy=(x_values[0], 0.0),
                    xytext=(x_values[0] + 0.05, -0.40),
                    color='blue', fontsize=11, ha='left',
                    arrowprops=dict(arrowstyle='->', color='blue', lw=2))

        legend = [
            patches.Patch(color="#27ae60", label="Accepted by IK service"),
            patches.Patch(color="#c0392b", label="Rejected by IK service"),
        ]
        ax.legend(handles=legend, loc='upper right')

        pct = 100.0 * results.sum() / results.size
        ax.set_xlabel("X (m) — distance in front of robot")
        ax.set_ylabel("Y (m) — left (-) / right (+) of robot")
        ax.set_title(
            f"Reachability via /solve_surface_ik\n"
            f"2cm | Accepted: {int(results.sum())}/{results.size} "
            f"({pct:.1f}%)")

        path = os.path.join(
            self.results_dir, "reachability_via_IKservice_heatmap.png")
        plt.savefig(path, dpi=150, bbox_inches='tight')
        self.get_logger().info(f"Heatmap saved: {path}")
        plt.show()
        self.get_logger().info("=== Done ===")


def main(args=None):
    rclpy.init(args=args)
    node = ReachabilityViaService()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()