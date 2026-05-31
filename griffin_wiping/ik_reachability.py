#!/usr/bin/env python3
"""
SECTION 1: Reachability Heatmap (real MoveIt IK + arm model)
Scene uses spec dimensions: counter 120x60 cm, mirror 90x60 cm.
Layout: counter flat on the LEFT (wiped from above); mirror vertical
on the RIGHT (wiped from the side). Only positions are tuned for reach;
dimensions are exactly per spec.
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

from geometry_msgs.msg import PoseStamped, Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import PositionIKRequest, RobotState, MoveItErrorCodes
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Header
from sensor_msgs.msg import JointState


# ============ SHARED SCENE (spec dimensions) ============
COUNTER_SIZE = [1.20, 0.60, 0.03]      # 120 x 60 cm slab
COUNTER_POS = [0.50, -0.25, -0.015]    # centered front-left, top at z=0
COUNTER_TOP_Z = 0.0
MIRROR_SIZE = [0.60, 0.02, 0.90]       # 60 wide(x) x 90 tall(z), thin(y)
MIRROR_POS = [0.45, 0.28, 0.50]        # vertical panel on the right
FAUCET_SIZE = [0.06, 0.06, 0.25]
FAUCET_XY = (0.45, -0.10)


class ReachabilityAnalyzer(Node):

    def __init__(self):
        super().__init__('reachability_analyzer')
        self.get_logger().info("=== Reachability Analyzer Starting ===")

        self.faucet_radius = 0.045
        # 60x60 patch at 2cm over the counter region (left side)
        self.wipe_clearance = 0.08
        self.x_min, self.x_max = 0.25, 0.85
        self.y_min, self.y_max = -0.55, 0.05
        self.step = 0.02

        self.results_dir = os.path.join(
            os.path.expanduser("~"), "griffin_wiping_results")
        os.makedirs(self.results_dir, exist_ok=True)

        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self.current_joint_state = None
        self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 10)
        self.scene_pub = self.create_publisher(
            PlanningScene, '/planning_scene', 10)

        self.get_logger().info("Waiting for /compute_ik service...")
        self.ik_client.wait_for_service(timeout_sec=15.0)
        self.get_logger().info("/compute_ik service found!")

        self.get_logger().info("Waiting for joint states...")
        start = self.get_clock().now().nanoseconds / 1e9
        while self.current_joint_state is None:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.get_clock().now().nanoseconds / 1e9 - start > 10.0:
                self.get_logger().warn("No joint states - using zeros")
                break
        self.get_logger().info("Joint states received!")
        time.sleep(1.0)

        self.setup_planning_scene()
        self.run_reachability_sweep()

    def joint_state_callback(self, msg):
        self.current_joint_state = msg

    def setup_planning_scene(self):
        self.get_logger().info("Adding obstacles to planning scene...")
        countertop = self.make_box("countertop", COUNTER_SIZE, COUNTER_POS)
        mirror = self.make_box("mirror", MIRROR_SIZE, MIRROR_POS)
        faucet = self.make_box(
            "faucet", FAUCET_SIZE,
            [FAUCET_XY[0], FAUCET_XY[1], COUNTER_TOP_Z + FAUCET_SIZE[2]/2])

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [countertop, mirror, faucet]
        self.scene_pub.publish(scene)
        self.get_logger().info("Planning scene published!")
        time.sleep(1.5)

    def make_box(self, name, size, pos):
        obj = CollisionObject()
        obj.id = name
        obj.header = Header()
        obj.header.frame_id = "world"
        shape = SolidPrimitive()
        shape.type = SolidPrimitive.BOX
        shape.dimensions = size
        pose = Pose()
        pose.position.x = pos[0]
        pose.position.y = pos[1]
        pose.position.z = pos[2]
        pose.orientation.w = 1.0
        obj.primitives = [shape]
        obj.primitive_poses = [pose]
        obj.operation = CollisionObject.ADD
        return obj

    def run_reachability_sweep(self):
        self.get_logger().info("Starting reachability sweep...")
        x_values = np.arange(self.x_min, self.x_max, self.step)
        y_values = np.arange(self.y_min, self.y_max, self.step)
        z_height = COUNTER_TOP_Z + self.wipe_clearance

        results = np.zeros((len(y_values), len(x_values)))
        csv_data = []
        total = len(x_values) * len(y_values)
        tested = 0

        for col, x in enumerate(x_values):
            for row, y in enumerate(y_values):
                reachable = self.check_ik(x, y, z_height)
                results[row, col] = 1.0 if reachable else 0.0
                csv_data.append([round(x, 3), round(y, 3),
                                  round(z_height, 3),
                                  1 if reachable else 0])
                tested += 1
                if tested % 50 == 0:
                    self.get_logger().info(
                        f"Progress: {tested}/{total} "
                        f"({100*tested/total:.0f}%)")

        csv_path = os.path.join(self.results_dir, "reachability.csv")
        with open(csv_path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(["x_m", "y_m", "z_m", "reachable"])
            w.writerows(csv_data)
        self.get_logger().info(f"CSV saved: {csv_path}")

        self.draw_heatmap(results, x_values, y_values)

    def check_ik(self, x, y, z):
        request = GetPositionIK.Request()
        ik_req = PositionIKRequest()
        ik_req.group_name = "ur_manipulator"
        ik_req.ik_link_name = "tool0"
        rs = RobotState()
        if self.current_joint_state is not None:
            rs.joint_state = self.current_joint_state
        ik_req.robot_state = rs

        pose = PoseStamped()
        pose.header.frame_id = "world"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        pose.pose.orientation.x = 1.0   # tool points DOWN (counter)
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = 0.0
        pose.pose.orientation.w = 0.0

        ik_req.pose_stamped = pose
        ik_req.timeout.sec = 0
        ik_req.timeout.nanosec = 500_000_000   # 0.5s, less noise
        ik_req.avoid_collisions = True
        request.ik_request = ik_req

        future = self.ik_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.5)
        if future.done():
            return future.result().error_code.val == 1
        return False

    def draw_heatmap(self, results, x_values, y_values):
        self.get_logger().info("Drawing heatmap...")
        fig, ax = plt.subplots(figsize=(11, 9))
        cmap = mcolors.ListedColormap(["#c0392b", "#27ae60"])
        ax.imshow(results,
                  extent=[x_values[0], x_values[-1],
                          y_values[0], y_values[-1]],
                  origin='lower', cmap=cmap, vmin=0.0, vmax=1.0,
                  aspect='auto')

        fx, fy = FAUCET_XY
        ax.add_patch(patches.Circle((fx, fy), self.faucet_radius,
                     fill=False, edgecolor='orange',
                     linestyle='--', linewidth=2))
        ax.annotate("Faucet", xy=(fx, fy + self.faucet_radius),
                    color='orange', fontsize=11, ha='center')
        ax.annotate("Robot base\n(x=0, y=0)",
                    xy=(x_values[0], 0.0),
                    xytext=(x_values[0] + 0.05, -0.40),
                    color='blue', fontsize=11, ha='left',
                    arrowprops=dict(arrowstyle='->', color='blue', lw=2))

        legend_items = [
            patches.Patch(color="#27ae60", label="Reachable"),
            patches.Patch(color="#c0392b", label="Unreachable"),
            patches.Patch(facecolor='none', edgecolor='orange',
                          linestyle='--', label="Faucet obstacle"),
        ]
        ax.legend(handles=legend_items, loc='upper right')

        reachable_pct = 100.0 * results.sum() / results.size
        ax.set_xlabel("X position (m) — distance in front of robot")
        ax.set_ylabel("Y position (m) — left (-) / right (+) of robot")
        ax.set_title(
            f"UR5 Reachability Heatmap — Counter Surface\n"
            f"Resolution: 2cm | Coverage: "
            f"{int(results.sum())}/{results.size} points "
            f"({reachable_pct:.1f}%)")

        img_path = os.path.join(self.results_dir, "reachability_heatmap.png")
        plt.savefig(img_path, dpi=150, bbox_inches='tight')
        self.get_logger().info(f"Heatmap saved: {img_path}")
        plt.show()
        self.get_logger().info("=== Section 1 Complete! ===")


def main(args=None):
    rclpy.init(args=args)
    node = ReachabilityAnalyzer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()