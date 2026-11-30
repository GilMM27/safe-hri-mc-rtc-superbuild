# Controller use of last-known human pose

The running isolated mc_mujoco SSM/PFL session now enables
`SMPL_LIVE_HOLD_FOR_CONTROL=1` with `SMPL_LIVE_TIMEOUT_S=5`.
When NLF observations are invalid or expire, the last accepted human mesh,
skeleton and capsules remain fixed. Distances are continually recomputed
against the robot's current simulator state. SSM/PFL receives those distances
with zero **modeled** human velocity; this describes the frozen simulation
model, not a measurement that the real person stopped moving.

The MuJoCo overlay keeps the last completed distance arrows visible while the
asynchronous worker measures a newly accepted pose, up to the controller's
configured `MaxSampleAgeSeconds`. The controller applies its own sample-age and
robot-witness checks. The live bridge probe reports
`distance_sequence` and `distance_age_s`; a rising sequence during a producer
pause verifies that the held pose is being remeasured against the robot.

This is an explicit simulation policy. The default remains guarded mode when
the environment flag is absent/0. Source tracking stays marked stale, and the
GUI reports HELD for control / modeled human velocity zero. No human pose is
invented before the first accepted pose. Incomplete geometry, packet identity,
nonfinite values, mismatched pose/query revisions, worker failures, controller
distance-query age/witness checks, and QP constraints remain enforced.

Measured source-timestamp velocities resume when consecutive valid observations
are available. After an invalid gap or for the first known pose, the policy
uses zero modeled velocity until a measured velocity estimate exists.

## Verification

- All four default live tests passed, retaining the original stale-input pause.
- The explicit held-control native test passed: invalid observations and expiry
  keep controller-ready distances and zero velocity for all 98 pairs; live
  movement resumes measured source-time velocity.
- A real producer pause lasted 6.25 seconds. At source age
  6.516 seconds, geometry revision 176 and
  root position [1.76262, 0.311494, 0.605254] stayed unchanged. Tracking was
  stale while controller and display snapshots remained available.
- The final 600 logged control ticks during that gap contained
  600 successful QP solves, 600 running-control samples,
  all 98 pairs active, and no fallback reason. The sender process was resumed
  automatically after the test.

Evidence: `control-hold-dropout.json`, `control-hold-qp-validation.json`,
`control-hold-log-snapshot.csv`, `control-hold-default-tests.log`,
`control-hold-enabled-test.log`, `control-hold-simulator-build.log`.
Current simulator output is `ssmpfl-control-hold.log`.

Use the existing SSM/PFL command with these environment settings:

```sh
SMPL_LIVE_TIMEOUT_S=5 SMPL_LIVE_HOLD_FOR_CONTROL=1
```

The timeout marks observation freshness; in this mode expiration switches to
the frozen model instead of stopping control solely because tracking is stale.
Human physical contacts remain disabled, placement remains uncalibrated, and
this run does not establish real-robot protective coverage.
