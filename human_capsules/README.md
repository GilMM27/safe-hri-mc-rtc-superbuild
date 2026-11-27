# PANORAMICS capsule integration — development status

Isolated branch: `feat/panoramics-capsule-offline`. The active workspace,
shared install, controller configuration and simulator were not modified.

## Implemented and verified

- Header-only Eigen/FCL distance core with no MuJoCo dependency; distance and
  intersection results use HumanRobotDistance::Snapshot.
- A latest-input asynchronous worker.
- Recorded NLF-S conversion using canonical surface identities, uncertainty
  rejection and robust region-wise rigid fitting.
- Configured scene placement explicitly marked uncalibrated.
- Prototype mc_rtc and MuJoCo body-pose adapters accepting a common geometry
  profile. These headers are not yet compiled or connected to a controller.

Build core independently:

```
cmake -S human_capsules -B /tmp/panoramics-capsule-build \
  -DDISTANCE_API_INCLUDE=/home/gilberto/workspace/src/human_robot_distance_api/include
cmake --build /tmp/panoramics-capsule-build
ctest --test-dir /tmp/panoramics-capsule-build --output-on-failure
```

Converter accepts `--run`, `--canonical`, `--model`, `--placement`, `--output`
and `--panoramics-root`. Placement JSON contains a proper
`R_simulation_from_C0` matrix and `initial_torso_position_m`.
The output contains `capsules.npz` and `report.json`. It is not the SMPLH cache
format. Query identities must match the recorded runtime; currently the
converter supports only the inspected 20+192-query layout.

The verification output is `/tmp/panoramics-capsule-recording`, generated from
PANORAMICS run `20261125_162334_panoramics_nlf_s_so3`. It contains 315 frames;
most regions have 295 valid fits, left foot 294. These fit flags do not prove
anatomical accuracy or conservative body coverage.

## Required before phase one can be considered complete

- Package/pin a dedicated Python environment; the conversion test read the
  existing environment without changing it.
- Compile and test the mc_rtc adapter, define/load the shared collision geometry
  profile, and prove simulator-free robot-model queries.
- Connect capsule replay to the isolated simulator; validate both adapters on
  identical geometry/poses, with no shared configuration writes.
- Add recorded-time replay, stale-region persistence, velocity/timestamp
  handling and opt-in datastore publication.
- Validate skeleton-free visualization, arrows, full data-path consistency,
  missing-frame behavior, and produce query timing/jitter/coverage reports.
- Add exception handling to the async worker before using it in a controller.

No live input, physical contacts, hardware calibration, protective envelopes,
or physical robot operation has been implemented or validated.
