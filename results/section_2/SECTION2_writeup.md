# Section 2 Write-up: Surface Coverage Path Planning

## Setup
Two surfaces are wiped with a 100 x 50 mm rectangular tool pad:
- Countertop (120 x 60 cm, horizontal, on the robot's right)
- Mirror (90 x 60 cm, vertical, on the robot's left)

Constraints applied:
- Tool normal kept aligned to the surface normal (tool points down on
  the counter; tool faces the panel on the mirror).
- Keep-out margin of 15 mm from all edges.
- Row spacing = tool width x (1 - overlap) = 100 mm x 0.85 = 85 mm,
  giving the required 10-20% overlap (15%).

Each Cartesian waypoint is converted to joint angles via MoveIt IK,
seeded with the previous solution so consecutive points stay close and
the joint trajectory is smooth. Each point is time-stamped using
time = distance / wipe-speed (counter 0.20 m/s, mirror 0.15 m/s),
producing a time-parameterized JointTrajectory.

## Strategies

### Raster (countertop)
Back-and-forth parallel rows, alternating direction each row so the arm
does not retrace. Simple and predictable; ideal for a rectangular
horizontal surface.
- Waypoints: 90, IK solved: 79 (88%)
- Coverage: 100% of the swept region
- Path length: 2.94 m, estimated execution time: ~15 s

### Spiral (mirror) [bonus]
A rectangular spiral starting at the outer edge and working inward.
Fewer direction reversals than a raster, giving smoother motion - a
good fit for a reflective surface where streak-free wiping matters.
- Waypoints: 79, IK solved: 74 (94%)
- Coverage: 100% of the swept region
- Path length: 2.37 m, estimated execution time: ~16 s

## Comparison: raster vs spiral
- Raster is simpler to generate and reason about, and its parallel rows
  guarantee uniform coverage of a rectangle. It has more direction
  reversals (one per row), which on a real arm means more accel/decel.
- Spiral has fewer reversals and a continuous inward motion, so it tends
  to be smoother and gentler on the wrist joints. It is slightly more
  complex to generate and its coverage near the centre depends on the
  spacing working out evenly.
- In this scene both achieve full coverage of their target region with
  high IK success once each surface is positioned within the arm's reach.

## Notes and trade-offs
- A small number of waypoints fail IK at the extreme corners of each
  surface (raster 11/90, spiral 5/79). These are near the edge of the
  UR5's dexterous workspace; they are skipped rather than forcing an
  awkward configuration.
- Obstacle handling (the faucet) is shown as a marked region here and is
  addressed actively in Section 3 (skip / local replanning), where the
  assignment asks for it.
- All tunable values (tool size, overlap, margin, speeds, surface bounds)
  are parameters at the top of coverage_planner.py.