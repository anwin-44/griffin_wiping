# Griffin Labs Manipulation Take-Home: Surface Wiping with a 6-DOF Arm

A ROS 2 + MoveIt 2 system that plans and executes wiping motions over a
countertop and a mirror, covering three areas: reachability/kinematics,
coverage path planning, and contact-aware force control.

## Hardware note
The brief targets the AgileX Piper arm. I did not have a Piper model
available, so I substituted a **Universal Robots UR5** (also 6-DOF) with
the standard MoveIt config. All logic is arm-agnostic; only the URDF /
group names differ. Group name: `ur_manipulator`, end-effector: `tool0`,
planning frame: `world`.

## Scene (assignment spec dimensions, kept exactly)
- Countertop slab: **120 x 60 cm**, horizontal, on the robot's **right**
  (negative y).
- Vertical mirror: **90 x 60 cm**, on the robot's **left** (positive y).
- Faucet: small obstacle on the counter.
- Tool pad: **100 x 50 mm**.

Only the *positions* of the surfaces were chosen so they sit inside a
floor-mounted UR5's reach; the *dimensions* are exactly per spec. The
counter is on the right (wiped tool-down) and the mirror is on the left
(wiped tool-sideways) so they do not overlap and both are reachable.

---

## Prerequisites

### 1. ROS 2 Humble + MoveIt 2
```bash
sudo apt update
sudo apt install ros-humble-moveit
```

### 2. UR5 packages (build from source)
The UR description, driver, and MoveIt config packages must be built
from source. Clone these into a workspace (e.g. `~/griffin_ws/src/`):
```bash
mkdir -p ~/griffin_ws/src && cd ~/griffin_ws/src

# UR5 description (URDF + meshes)
git clone -b humble https://github.com/UniversalRobots/Universal_Robots_ROS2_Description.git

# UR5 driver (includes ur_moveit_config launch files)
git clone -b humble https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver.git

# Joint state publisher
git clone -b ros2 https://github.com/ros/joint_state_publisher.git
```

Build:
```bash
cd ~/griffin_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

### 3. Python dependencies
numpy, matplotlib, pillow (matplotlib usually pulls pillow).
```bash
pip install numpy matplotlib pillow
```

---

## Build the assignment package
```bash
# Create a workspace
mkdir -p ~/ur5arm_ws/src
cd ~/ur5arm_ws/src

# Clone the package
git clone https://github.com/anwin-44/griffin_wiping.git

# Build
cd ~/ur5arm_ws
colcon build --packages-select griffin_wiping
source install/setup.bash
```

---

## Running

**Important:** every terminal must source three things before running any
command:
```bash
source /opt/ros/humble/setup.bash
source ~/griffin_ws/install/setup.bash     # UR5 packages
source ~/ur5arm_ws/install/setup.bash      # this package (Terminal 3+)
```

**Note:** matplotlib plots block with `plt.show()` — close each plot
window to let the node continue.

---

### Section 1 — Kinematics & Reachability

#### Direct heatmap (3 terminals)

**Terminal 1 — MoveIt:**
```bash
ros2 launch ur_moveit_config ur_moveit.launch.py \
     ur_type:=ur5 use_fake_hardware:=true fake_sensor_commands:=true
```
Wait for "You can start planning now!".

**Terminal 2 — joint states + TF:**
```bash
ros2 launch ur_description view_ur.launch.py ur_type:=ur5 launch_rviz:=false
```

**Terminal 3 — run the reachability heatmap:**
```bash
ros2 run griffin_wiping ik_reachability
```

This publishes the planning scene (counter, mirror, faucet visible in
RViz) and sweeps a 60x60 cm patch at 2 cm resolution, producing a
heatmap PNG + CSV.

#### Service-based heatmap (4 terminals)

Keep Terminals 1 and 2 running from above.

**Terminal 3 — start the IK service:**
```bash
ros2 run griffin_wiping ik_service
```
Leave it running. This provides the `/solve_surface_ik` service.

**Terminal 4 — run the service-based heatmap:**
```bash
ros2 run griffin_wiping ik_reachability_via_service
```

This calls `/solve_surface_ik` for each grid cell, demonstrating
that the IK service is the validation backend for the reachability map.

#### IK service verification (manual tests)
With the IK service running in Terminal 3, test the three behaviors:

Accept (surface-aligned, reachable):
```bash
ros2 service call /solve_surface_ik moveit_msgs/srv/GetPositionIK \
  "{ik_request: {group_name: 'ur_manipulator', ik_link_name: 'tool0', \
  pose_stamped: {header: {frame_id: 'world'}, pose: {position: \
  {x: 0.5, y: -0.25, z: 0.08}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}}}"
```

Reject (misaligned tool):
```bash
ros2 service call /solve_surface_ik moveit_msgs/srv/GetPositionIK \
  "{ik_request: {group_name: 'ur_manipulator', ik_link_name: 'tool0', \
  pose_stamped: {header: {frame_id: 'world'}, pose: {position: \
  {x: 0.5, y: -0.25, z: 0.08}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}}"
```

Reject (unreachable):
```bash
ros2 service call /solve_surface_ik moveit_msgs/srv/GetPositionIK \
  "{ik_request: {group_name: 'ur_manipulator', ik_link_name: 'tool0', \
  pose_stamped: {header: {frame_id: 'world'}, pose: {position: \
  {x: 1.5, y: 0.0, z: 0.3}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}}}"
```

Outputs in `results/section_1/`.

---

### Section 2 — Coverage Path Planning (3 terminals)

Terminals 1 and 2 as above (MoveIt + joint states).

**Terminal 3:**
```bash
ros2 run griffin_wiping coverage_planner
```

Generates a raster path (counter, tool-down) and a spiral path (mirror,
tool-sideways). Each path is converted to a time-parameterized joint
trajectory, metrics are reported (coverage %, path length, execution
time), and path markers are published on `/coverage_markers`.

To see the paths in RViz: Add -> MarkerArray -> set topic to
`/coverage_markers`. The node keeps publishing while running.

Outputs in `results/section_2/`.

---

### Section 3 — Contact-Aware Force Control (1 terminal, standalone)

No MoveIt or joint states needed. Run directly:
```bash
ros2 run griffin_wiping force_controller
```

Runs three demos in sequence:
1. **Counter wipe** — force tracks 10 N (+-2), faucet skip visible.
2. **Mirror wipe** — force tracks 6 N (+-1.5).
3. **Overload demo** — surface bump drives force above 15 N, back-off fires.

Each demo produces a static plot (.png), a log (.csv), and an animated
gif (.gif). Close each plot window to proceed.

Outputs in `results/section_3/`.

---

## Design notes & trade-offs
- **IK**: poses are validated through a custom `/solve_surface_ik` service
  that first checks tool-to-surface-normal alignment (+-10 deg) and then
  reachability via MoveIt. Collisions are disabled for the bulk
  reachability sweep (a kinematic question) and enabled for single-pose
  checks.
- **Reachability**: a floor-mounted UR5 reaches ~0.85 m. Far cells and the
  faucet region show up as unreachable — expected workspace limits, not
  bugs. The service-based heatmap (~87%) is cleaner than the direct one
  (~55%) because it uses a longer IK timeout.
- **Coverage**: raster is simple and uniform for the rectangular counter;
  spiral has fewer reversals and suits the mirror. IK is seeded with the
  previous solution so trajectories stay smooth.
- **Force control**: on fake hardware there is no real F/T sensor, so the
  signal is simulated with a spring contact model (k=2000 N/m) and the
  (real) control loop runs against it. Behaviors shown: contact detection
  (>2 N), force tracking (10 N counter / 6 N mirror), faucet skip, and
  overload back-off (>15 N).
- **Parameters** (tool size, overlap, margins, speeds, force targets,
  thresholds, surface bounds) are grouped at the top of each node for easy
  tuning.

## Repository layout
```
griffin_wiping/
├── griffin_wiping/
│   ├── ik_service.py                  # /solve_surface_ik service
│   ├── ik_reachability.py             # heatmap via /compute_ik
│   ├── ik_reachability_via_service.py # heatmap via our service
│   ├── coverage_planner.py            # raster + spiral coverage
│   └── force_controller.py            # contact-aware control + gifs
├── results/
│   ├── section_1/   # heatmaps, IK proof, RViz scene, writeup
│   ├── section_2/   # paths, trajectories, metrics, writeup
│   └── section_3/   # force plots, gifs, logs, writeup
├── package.xml
├── setup.py
└── README.md
```