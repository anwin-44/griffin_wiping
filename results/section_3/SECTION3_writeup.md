# Section 3 Write-up: Contact-Aware Wiping Control

## Approach
The wiping task runs on fake hardware, which has no real force/torque
sensor. As the brief allows ("simulated wrist force/torque sensor"), the
sensor signal is SIMULATED with a spring contact model and the control
loop runs against it. The controller logic is real; only the force
reading is synthetic.

Contact model (simulated F/T sensor):
    Fz = k * penetration        when the tool is below the surface
    Fz = 0                      when the tool is above the surface
with stiffness k = 2000 N/m. The loop runs at 20 Hz (dt = 0.05 s).

## Control state machine
Each timestep reads Fz and selects a mode:
1. APPROACH - no contact yet (|Fz| <= 2 N). The tool descends slowly
   (3 mm/step) at reduced speed until contact is made.
2. FORCE - in contact (2 N < |Fz| <= 15 N). A proportional law adjusts
   the pressing depth to drive the force to its target:
       depth -= kp * (target - Fz),  kp = 2e-4 m/N
   The tool advances along the path at the wipe speed.
3. BACKOFF - overload (|Fz| > 15 N). The tool retracts (6 mm/step) and
   stops advancing until the force is safe again.
4. SKIP - over the faucet. The tool lifts clear (force -> 0) and keeps
   moving forward, then re-approaches on the far side.

## Targets (per the brief)
- Counter: 10 N (+-2), wipe speed 0.20 m/s (within 0.15-0.25).
- Mirror : 6 N (+-1.5), wipe speed 0.15 m/s (within 0.10-0.20).

## Results
Each demo produces a static plot (.png), a log (.csv), and an animated
demo (.gif).

- counter (counter_force_velocity.png / counter_demo.gif): force rises
  through the 2 N contact line and settles on 10 N inside the +-2 N band;
  avg contact force 9.2 N. The faucet is visible as the force dropping to
  0 (tool lifted) with a matching velocity dip, then re-approach and
  re-contact.
- mirror (mirror_force_velocity.png / mirror_demo.gif): force rises
  smoothly to 6 N and holds inside the +-1.5 N band; avg contact force
  5.9 N. No faucet on the mirror, so the trace is a clean approach-hold.
- overload (overload_force_velocity.png / overload_demo.gif): a
  deliberate surface bump drives the force to a 22 N peak (above the 15 N
  limit); the controller backs off (force collapses, velocity -> 0) and
  recovers to the 10 N target. This shows the safety overload behavior
  firing.

## Behaviors demonstrated
1. Contact detection: switch to force control once |Fz| > 2 N.
2. Force tracking: force held within tolerance of the target on both
   surfaces.
3. Faucet handling: skip (lift over) then resume.
4. Overload safety: back-off when |Fz| > 15 N.

## Trade-offs and notes
- A proportional (P) controller is enough to hold a steady target against
  a static surface. On real hardware a PI term would remove small
  steady-state error and a force/velocity limit would smooth the
  approach-to-contact transient.
- The faucet is handled by a simple position-based skip zone. A more
  general system would detect the obstacle from the planning scene or a
  force spike and replan locally; skipping is the most robust option for
  a known fixed obstacle.
- All thresholds, gains, targets, and speeds are parameters at the top of
  force_controller.py, so the same controller adapts to other surfaces by
  changing configuration only.
- Because the F/T signal is simulated, absolute force values are model
  outputs, not measurements; the value is in showing correct control
  structure and responses, which transfer directly to a real F/T sensor.