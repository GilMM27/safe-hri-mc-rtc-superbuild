# Live fitted-pose streaming — verified 2026-11-26

The connected Insta360 camera is streaming dense NLF-S observations into
fixed-shape SMPL fitting and the visible mc_mujoco window. The mesh, 24-joint
skeleton and collision capsules update from the same accepted live packet.
Kinova is held stationary and human physical contacts are disabled.

The current producer is `producer-resumed.log`, with recorded observations in
`observations-resumed/`. It reuses an accepted SO(3) orientation from the same
uninterrupted camera-stream session, then detects the current target without
requiring another T-pose. This option checks the prior acceptance and matching
camera socket/dimensions. It is valid only while the camera orientation stays
unchanged; normal startup still performs the original orientation gate. The
shape remains fixed from the previously validated camera fit.

## Real live verification

At the saved audit point, the current producer had published 473 packets,
including 408 available fits, with 0 queued observations dropped. Median
fit-and-publication cost was 102.9 ms. Source-receive to fitted-pose
publication age was 284.6 ms median and
348.5 ms p95. This excludes camera exposure, encoding and
transport before frame reception. Median weighted fit residual was
32.4 mm. These timings are for concurrent live camera capture,
NLF inference, fitting and visible rendering, unlike the isolated offline fit.

During the audited last 30 seconds, 90 of 150 sampled simulator
statuses were fresh, and 75 contained available distance snapshots.
All 75 available snapshots matched the displayed pose revision. The
remaining samples were correctly unavailable due to expired/invalid input or
an asynchronous query still processing the current pose. The receive-age
threshold is 0.5 seconds. The displayed root position changed by
[0.29334000000000016, 0.174157, 0.148706] metres across the sampled window, confirming advancing
camera-driven poses. No packets were rejected by the native contract checks.

`gui-live.png` captures the visible live mesh and distance arrows. The stream
and GUI are left running. `live-validation.json` and
`simulator-observed.jsonl` contain the numerical evidence; current status is
in `simulator-status.json` and producer timing/residuals in
`latest.producer.jsonl`.

## Implementation and checks

- Latest-observation fitting worker, three iterations, fixed subject shape and
  one configured camera-to-scene placement; no independent scale fitting.
- Exactly-once rotation into physical-camera C0 before fitting; metre geometry
  and source timestamps remain independent of simulator time.
- Versioned atomic local packets with session/sequence IDs, shape/topology
  identity, timestamps, validity, 99 qpos values and 6,890 posed vertices.
- Nonblocking simulation-side polling, quaternion/dimension/identity validation,
  out-of-order rejection, session restart handling and freshness expiry.
- Invalid or expired input holds the mesh, marks it amber, and makes distances
  unavailable. Before any accepted live pose the surface is hidden.
- Sustained rejected observations trigger the existing YOLO redetection path
  in live mode without accepting those rejected poses.
- Human capsule velocities are unavailable because directly assigned poses do
  not supply measured joint velocities. Kinova is held at its initial joint
  positions. No physical robot connection is involved.
- Four live tests pass: cross-language packet contracts; native live mesh/all-24-
  joints/distance consistency with invalid hold/recovery/expiry; redetection
  without weakening acceptance; and accepted-orientation/same-stream resume
  guards. Seven existing SMPL tests also pass.
- Native live probes and the complete simulator build passed. Python compilation
  and `git diff --check` passed. The shared PANORAMICS checkout was preserved.

Reproduction commands and packet contracts are in README.md under “Live fitted-
pose streaming”. The runtime files and source archives are under
`/home/gilberto/workspace/safe-rl-qp-mc-rtc-superbuild/datasets/panoramics-smpl/live`. Camera and simulator logs are `camera.log` and
`simulator.log`; test/build logs are saved beside them.

Placement remains configured and uncalibrated. This live visualization does not
establish physical body coverage or hardware safety. New subjects need a new
shape fit and matching cache. Measured camera-to-robot calibration, exposure
timestamps and physical robot operation remain separate work.
