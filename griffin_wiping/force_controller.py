#!/usr/bin/env python3
"""
SECTION 3: Contact-Aware Wiping Control
========================================
Standalone simulation of a force-controlled wiping pass.

Because we run on fake hardware (no real F/T sensor), we SIMULATE the
wrist force/torque sensor with a spring contact model:
    Fz = k * penetration_depth      (when tool is below the surface)
    Fz = 0                          (when tool is above the surface)
The CONTROLLER logic is real; only the force signal is simulated -
exactly what "simulated wrist force/torque sensor" in the brief implies.

Control behavior (per the assignment):
  1. Switch to FORCE control once |Fz| > 2 N (contact detected).
  2. Maintain a target force while wiping
       - counter: 10 N (+-2), speed 0.15-0.25 m/s
       - mirror : 6 N  (+-1.5), speed 0.10-0.20 m/s
  3. Back off if |Fz| > 15 N (safety overload).
  4. Handle the faucet by SKIPPING (lift over it -> force drops to 0).
  5. Log and plot force vs time and velocity vs time, plus an animated gif.

Three demos run in sequence:
  - counter wipe (with faucet skip)
  - mirror wipe
  - overload demo (a surface bump drives force > 15 N to show back-off)

Each demo produces: a static plot (.png), a log (.csv), and a demo (.gif).
"""

import rclpy
from rclpy.node import Node
import numpy as np
import csv
import os
import matplotlib.pyplot as plt


class ForceController(Node):

    def __init__(self):
        super().__init__('force_controller')
        self.get_logger().info("=== Force Controller (sim) Starting ===")

        # ============ PARAMETERS (configurable) ============
        # Contact model
        self.surface_stiffness = 2000.0   # N/m (spring constant k)
        self.dt = 0.05                     # control timestep (s) -> 20 Hz

        # Contact / safety thresholds
        self.contact_threshold = 2.0       # N: switch to force control above this
        self.overload_threshold = 15.0     # N: back off above this

        # Proportional force controller gain (m per N of error)
        self.kp_force = 0.0002

        # Surface targets: (target force N, wipe speed m/s, tolerance N)
        self.surfaces = {
            "counter": {"target_force": 10.0, "speed": 0.20,
                        "tolerance": 2.0},
            "mirror":  {"target_force": 6.0,  "speed": 0.15,
                        "tolerance": 1.5},
        }

        # Faucet skip zone (along the counter path, in x): lift over it
        self.faucet_skip_x = (0.42, 0.50)

        self.results_dir = os.path.join(
            os.path.expanduser("~"), "griffin_wiping_results")
        os.makedirs(self.results_dir, exist_ok=True)

        # Run demos
        self.run_surface("counter")
        self.run_surface("mirror")
        self.run_overload_demo()

        self.get_logger().info("=== Section 3 Complete! ===")

    # ======================================================
    # SIMULATED F/T SENSOR (spring contact model)
    # ======================================================
    def read_force(self, tool_z, surface_z, in_contact_allowed=True):
        """
        Simulate the wrist Fz reading.
        penetration = how far the tool is BELOW the surface.
          tool above surface -> penetration <= 0 -> Fz = 0 (no contact)
          tool below surface -> Fz = k * penetration
        If in_contact_allowed is False (skipping faucet), force = 0.
        """
        if not in_contact_allowed:
            return 0.0
        penetration = surface_z - tool_z
        if penetration <= 0.0:
            return 0.0
        return self.surface_stiffness * penetration

    # ======================================================
    # ONE SURFACE WIPE (force-controlled pass)
    # ======================================================
    def run_surface(self, surface):
        cfg = self.surfaces[surface]
        target = cfg["target_force"]
        speed = cfg["speed"]
        tol = cfg["tolerance"]
        self.get_logger().info(
            f"--- Wiping {surface}: target={target}N, speed={speed}m/s ---")

        x_start, x_end = 0.32, 0.78
        surface_z = 0.0
        tool_z = 0.05            # start above the surface
        mode = "APPROACH"
        x = x_start

        t_log, f_log, v_log, mode_log = [], [], [], []
        t = 0.0

        while x <= x_end:
            skipping = (surface == "counter" and
                        self.faucet_skip_x[0] <= x <= self.faucet_skip_x[1])

            if skipping:
                # lift over the faucet: no contact, keep moving forward
                mode = "SKIP"
                tool_z = 0.05
                vel = speed
            else:
                fz = self.read_force(tool_z, surface_z)

                if abs(fz) <= self.contact_threshold:
                    # not in contact (initial approach OR re-approach after skip)
                    mode = "APPROACH"
                    tool_z -= 0.003
                    vel = 0.05
                elif abs(fz) > self.overload_threshold:
                    # safety: too much force -> back off
                    mode = "BACKOFF"
                    tool_z += 0.005
                    vel = 0.0
                else:
                    # in contact -> force control
                    mode = "FORCE"
                    error = target - fz
                    tool_z -= self.kp_force * error
                    vel = speed

            fz = self.read_force(tool_z, surface_z,
                                 in_contact_allowed=not skipping)
            x += vel * self.dt
            t += self.dt
            t_log.append(t)
            f_log.append(fz)
            v_log.append(vel)
            mode_log.append(mode)
            if t > 60.0:
                break

        in_contact = [f for f, m in zip(f_log, mode_log) if m == "FORCE"]
        avg_f = np.mean(in_contact) if in_contact else 0.0
        self.get_logger().info(
            f"[{surface}] steps={len(t_log)} | "
            f"avg contact force={avg_f:.1f}N (target {target}+-{tol}) | "
            f"max force={max(f_log):.1f}N")

        self.save_log(surface, t_log, f_log, v_log, mode_log)
        self.plot(surface, t_log, f_log, v_log, target, tol)
        self.make_gif(surface, t_log, f_log, v_log, target, tol)

    # ======================================================
    # OVERLOAD DEMO: force a spike > 15 N to show back-off
    # ======================================================
    def run_overload_demo(self):
        target = 10.0
        speed = 0.20
        tol = 2.0
        self.get_logger().info(
            "--- Overload demo: injecting a surface bump > 15 N ---")

        surface_z = 0.0
        tool_z = 0.05
        mode = "APPROACH"
        x = 0.32
        x_end = 0.78

        t_log, f_log, v_log, mode_log = [], [], [], []
        t = 0.0

        while x <= x_end:
            # sudden surface bump for a short stretch ->
            # tool is pressed much harder -> force spikes past 15 N
            bump = 0.012 if (0.50 <= x <= 0.56) else 0.0
            effective_surface_z = surface_z + bump

            fz = self.read_force(tool_z, effective_surface_z)

            if abs(fz) <= self.contact_threshold:
                mode = "APPROACH"
                tool_z -= 0.003
                vel = 0.05
            elif abs(fz) > self.overload_threshold:
                # SAFETY back-off: retract, stop advancing
                mode = "BACKOFF"
                tool_z += 0.006
                vel = 0.0
            else:
                mode = "FORCE"
                error = target - fz
                tool_z -= self.kp_force * error
                vel = speed

            fz = self.read_force(tool_z, effective_surface_z)
            x += vel * self.dt
            t += self.dt
            t_log.append(t)
            f_log.append(fz)
            v_log.append(vel)
            mode_log.append(mode)
            if t > 60.0:
                break

        peak = max(f_log)
        backoff_steps = sum(1 for m in mode_log if m == "BACKOFF")
        self.get_logger().info(
            f"[overload] steps={len(t_log)} | peak force={peak:.1f}N | "
            f"back-off steps={backoff_steps} (triggered above 15N)")

        self.save_log("overload", t_log, f_log, v_log, mode_log)
        self.plot("overload", t_log, f_log, v_log, target, tol)
        self.make_gif("overload", t_log, f_log, v_log, target, tol)

    # ======================================================
    # LOGGING + PLOTS + GIF
    # ======================================================
    def save_log(self, surface, t, f, v, mode):
        path = os.path.join(self.results_dir, f"{surface}_force_log.csv")
        with open(path, 'w', newline='') as fh:
            w = csv.writer(fh)
            w.writerow(["time_s", "force_N", "velocity_mps", "mode"])
            for i in range(len(t)):
                w.writerow([f"{t[i]:.3f}", f"{f[i]:.3f}",
                            f"{v[i]:.3f}", mode[i]])
        self.get_logger().info(f"Log saved: {path}")

    def plot(self, surface, t, f, v, target, tol):
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 8), sharex=True)

        ax1.plot(t, f, color='tab:red', linewidth=1.5, label="Fz (sim)")
        ax1.axhline(target, color='green', linestyle='--',
                    label=f"target {target} N")
        ax1.axhspan(target - tol, target + tol, color='green', alpha=0.15,
                    label=f"+-{tol} N band")
        ax1.axhline(self.contact_threshold, color='orange',
                    linestyle=':', label="contact 2 N")
        ax1.axhline(self.overload_threshold, color='purple',
                    linestyle=':', label="overload 15 N")
        ax1.set_ylabel("Force Fz (N)")
        ax1.set_title(f"{surface}: Force vs Time")
        ax1.legend(loc='upper right', fontsize=8)
        ax1.grid(True, alpha=0.3)

        ax2.plot(t, v, color='tab:blue', linewidth=1.5)
        ax2.set_ylabel("Velocity (m/s)")
        ax2.set_xlabel("Time (s)")
        ax2.set_title(f"{surface}: Velocity vs Time")
        ax2.grid(True, alpha=0.3)

        plt.tight_layout()
        path = os.path.join(self.results_dir,
                            f"{surface}_force_velocity.png")
        plt.savefig(path, dpi=150, bbox_inches='tight')
        self.get_logger().info(f"Plot saved: {path}")
        plt.show()

    def make_gif(self, surface, t, f, v, target, tol):
        """Animate the force/velocity curves drawing over time -> .gif."""
        from matplotlib.animation import FuncAnimation, PillowWriter

        t = np.array(t)
        f = np.array(f)
        v = np.array(v)

        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 7), sharex=True)

        ax1.axhline(target, color='green', linestyle='--',
                    label=f"target {target} N")
        ax1.axhspan(target - tol, target + tol, color='green', alpha=0.15)
        ax1.axhline(self.contact_threshold, color='orange',
                    linestyle=':', label="contact 2 N")
        ax1.axhline(self.overload_threshold, color='purple',
                    linestyle=':', label="overload 15 N")
        ax1.set_ylim(min(-1, f.min() - 2), max(16, f.max() + 2))
        ax1.set_xlim(t.min(), t.max())
        ax1.set_ylabel("Force Fz (N)")
        ax1.set_title(f"{surface}: contact-aware wiping")
        ax1.legend(loc='upper right', fontsize=8)
        ax1.grid(True, alpha=0.3)

        ax2.set_ylim(-0.02, v.max() + 0.03)
        ax2.set_xlim(t.min(), t.max())
        ax2.set_ylabel("Velocity (m/s)")
        ax2.set_xlabel("Time (s)")
        ax2.grid(True, alpha=0.3)

        line_f, = ax1.plot([], [], color='tab:red', linewidth=2)
        line_v, = ax2.plot([], [], color='tab:blue', linewidth=2)
        dot_f, = ax1.plot([], [], 'o', color='tab:red', markersize=6)

        n = len(t)
        step = max(1, n // 60)
        frames = list(range(1, n + 1, step)) + [n]

        def update(i):
            line_f.set_data(t[:i], f[:i])
            line_v.set_data(t[:i], v[:i])
            if i > 0:
                dot_f.set_data([t[i-1]], [f[i-1]])
            return line_f, line_v, dot_f

        anim = FuncAnimation(fig, update, frames=frames,
                             interval=80, blit=True)
        out = os.path.join(self.results_dir, f"{surface}_demo.gif")
        anim.save(out, writer=PillowWriter(fps=12))
        plt.close(fig)
        self.get_logger().info(f"GIF saved: {out}")


def main(args=None):
    rclpy.init(args=args)
    node = ForceController()
    rclpy.shutdown()


if __name__ == '__main__':
    main()