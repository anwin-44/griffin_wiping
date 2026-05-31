# Section 1 Write-up: Reachability Analysis

## Setup
A UR5 (6-DOF) is mounted at the world origin. The scene uses the
assignment's specified dimensions:
- Countertop slab: 120 x 60 cm, lying flat on the robot's right side.
- Vertical mirror: 90 x 60 cm, standing on the robot's left side.
- Faucet: a small obstacle on the counter.

A 60 x 60 cm patch of the countertop is sampled at 2 cm resolution.
For each cell, inverse kinematics is solved for a surface-aligned
end-effector pose (tool pointing straight down into the counter) using
MoveIt's KDL solver, with collision checking enabled.

## IK service (Deliverable 1)
A custom ROS 2 service, /solve_surface_ik, validates each requested
pose in two stages:
1. Surface alignment: the tool's pointing direction must be within
   +-10 deg of the surface normal; otherwise the pose is rejected.
2. Reachability: the pose is forwarded to MoveIt IK; if no collision-free
   joint solution exists, the pose is rejected.
The service returns the joint solution only when both checks pass.
This was verified with three tests: an aligned reachable pose (accepted),
a sideways pose (rejected: off surface-normal), and a far pose
(rejected: no IK solution).

## Where the arm CAN reach
The arm comfortably reaches the central and near region of the counter
on its right side. Routing every grid cell through the IK service, about
87% of the sampled patch is reachable. This is the UR5's natural working
envelope: far enough from the base to avoid self-collision, close enough
to remain within arm length.

## Where the arm CANNOT reach, and why
1. Far edge (large x): a solid unreachable band. The UR5's reach is
   ~0.85 m; beyond this no downward-aligned solution exists.
2. Faucet region: a blocked island. The faucet is a collision object;
   any solution placing the tool there collides with it and is rejected.
3. Scattered cells in the direct-MoveIt map are due to the numerical IK
   solver's finite per-call timeout occasionally failing on otherwise
   reachable cells - not true workspace gaps. The service-based map uses
   a longer timeout and is correspondingly cleaner.

## Design decisions
- Spec dimensions are kept exactly (120x60 counter, 90x60 mirror); only
  positions are chosen so the surfaces sit within the arm's reach. The
  counter is on the right, the mirror on the left, so they do not overlap.
- Surface alignment (tool into surface) is enforced by the IK service.
- Reachability is treated as a kinematic property; the reachability sweep
  reports where the arm can place the tool. Obstacle handling during
  motion is addressed in Sections 2-3.
- Two heatmaps are provided: one via MoveIt's /compute_ik directly (fast),
  and one via the /solve_surface_ik service (showing the IK service is the
  validation backend for the reachability map).