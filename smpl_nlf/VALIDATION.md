# Dense NLF → SMPL → separation validation, 2026-11-26

Implemented in `/home/gilberto/workspace/safe-rl-qp-mc-rtc-superbuild/smpl_nlf` and the existing
isolated `/home/gilberto/workspace/src/mc_mujoco` worktree. The original PANORAMICS
checkout's pre-existing changes were preserved. No shared install or user
configuration was edited, and the task-owned camera stream was stopped.

## Real camera sequence

The newly connected Insta360 ONE X2 supplied a new dense NLF-S recording:
`/home/gilberto/workspace/safe-rl-qp-mc-rtc-superbuild/datasets/panoramics-smpl/validation/camera-recording-02`. It contains 96 source
observations over 11.500 seconds, with 95 available predictions
and one missing final prediction. Each available observation stores 6,890
canonical SMPL vertices, 24 canonical joint-centre queries, the existing 20
markers and 192 support points, and their NLF-score uncertainties. Tracking
arrays retain their original 212-point layout. Dense outputs were exported
once into physical-camera C0 coordinates in metres.

Source timestamps are monotonic live-source receive times, not camera exposure
timestamps. The original measured timestamps and missing observation are
preserved through fitting and replay. Query identities, canonical/template and
checkpoint hashes are recorded. The source inference checkpoint hash was added
from the exact `weights_path` after this capture; the wrapper now records it
before inference. `smpl_frame_valid` flags are also explicit in the recording.

## Measured results

| Quantity | Result |
|---|---:|
| NLF inference median / p95 | 20.75 / 39.09 ms |
| Camera pipeline peak allocated GPU memory | 2.668 GiB |
| Shared shape fit, 32 sampled valid frames | 0.867 s |
| Fixed-shape per-frame fit median / p95 | 17.29 / 21.49 ms |
| Fitting peak allocated GPU memory | 0.464 GiB |
| Weighted vertex residual median / p95 | 15.71 / 25.40 mm |
| Unavailable observations | 1.042% |
| Maximum skeleton FK discrepancy, all available frames | 3.79e-07 m |
| Maximum portable/simulator capsule endpoint discrepancy | 3.88e-07 m |
| Median / p95 joint acceleration proxy | 1.517 / 12.643 m/s² |
| Exact FCL capsule distance worker median | 296.6 ms |
| Exact FCL mesh distance worker median | 10.914 s |

Peak camera-process memory includes startup orientation-gate model allocations.
Acceleration uses measured timestamp differences and consecutive valid frames;
it includes actual motion as well as prediction jitter. There is no ground
truth estimate of pure jitter. Fitting used three iterations, shared shape
estimation followed by `fit_with_known_shape`, and no independent frame scaling.

## Geometry, native replay and publication

The mesh faces were verified by matching all 189 shared body pose-blendshape
channels against the embedded SMPL tensors, rather than accepting a 6,890
vertex count. Exact checkpoint, topology, template and face hashes are in
`camera-fit/metadata.json`.

SMPL version-2 caches contain 24 joints, 99 qpos values in canonical joint order,
source timestamps and validity. Native playback maps joints by name into
MuJoCo's tree order. All 95 available real frames passed skeleton and capsule
checks. The native bridge replayed every observation, checked consistent
closest points/distances, held the last pose and suppressed snapshots at the
missing observation, and reset to source frame zero. The full exact-capsule
run produced 9408 region/link distance pairs. The CSV rounding check's maximum
closest-point discrepancy was 1.1e-05 m; the native validator checks
unrounded values at 1e-5 m.

Nine selected source poses plus reset were compared using exact FCL capsules
and meshes, yielding 980 matched region/link pairs. Capsule minus mesh
distance had median -41.78 mm, p05
-172.54 mm and p95
-8.24 mm; maximum absolute difference was
217.82 mm. These measurements use identical zero-joint
Kinova geometry/poses. They do not establish a conservative protective bound.
Capsules remain the default; exact mesh comparisons are offline measurements,
not a real-time capability claim. Asynchronous results are unavailable until
their source frame matches the displayed frame.

The complete modified `mc_mujoco` executable was built in a dedicated build
folder. A separate KinovaHoldController run used the normal
`HumanRobotDistance::Snapshot` datastore interface and the default SCH capsule
mode. It logged 17290 controller samples over 17.289 s,
including 9394 finite torso-distance samples. All seven robot
joint position ranges were exactly zero with `SMPL_STATIONARY_ROBOT=1`.
Published distances became unavailable after the final missing observation.
The process was stopped intentionally with SIGINT after 18 seconds.

The full scene's robot MJCF lacks the force/IMU sensors requested by its mc_rtc
module; the simulator reports this. No state-observation pipeline or sensor-based
calibration was used. The validation uses model kinematics and fixed joint
positions. It does not validate those sensors or real-robot behavior.

Provider ownership is checked before publication; a conflicting provider or an
unowned pre-existing snapshot raises an error. With no cache, playback does
not publish a snapshot. Human physical contacts are disabled. Scene placement
is configured and uncalibrated throughout. Live fitted streaming, camera-to-robot
calibration and hardware execution remain outside this implementation.

## Tests and artifacts

- Seven SMPL tests: dense query ordering/tracking preservation, recorded validity
  and sparse-recording rejection, invalid observations/timestamp gaps, single C0
  rotation, fixed-shape reconstruction/root placement, failed-fit handling, and
  original synthetic reconstruction. Pose/shape tests also verify mesh evaluation,
  all skeleton joints and capsule endpoints against MuJoCo.
- Existing SMPL-H suite: six tests passed; one physical-contact test skipped
  because its optional native binary was not supplied. Physical contacts are
  outside the SMPL replay mode.
- Native legacy SMPL-H fixture loaded and replayed frames 0, 1, 2 and reset 0
  under the unchanged 52-joint/211-qpos/FPS interpretation.
- Dedicated full simulator and native validator builds passed. The simulator
  CTest configuration contains no tests; runtime checks above provide evidence.
- Python compilation and `git diff --check` passed.

Reproduction commands and dependency pins are in `README.md` and
`requirements.txt`. Main generated artifacts under
`/home/gilberto/workspace/safe-rl-qp-mc-rtc-superbuild/datasets/panoramics-smpl/validation`:

- `camera-recording-02/`: newly captured dense observations and manifest.
- `camera-fit/fit.npz`: simulator-independent poses, fixed shape, translation,
  joints, vertices, timestamps, validity, uncertainties, residuals and timings.
- `camera-cache/`: version-2 native cache, mesh, skeleton, regions and portable
  `capsules.npz` endpoints/radii/validity with no simulator identifiers.
- `replay-first-frame.png`: fitted mesh beside stationary Kinova.
- `sequence-metrics.json`, `distance-comparison.json`, `full-simulator-metrics.json`.
- `camera-capsule-*-all.csv`, `camera-mesh-*.csv`: distance/closest-point evidence.
- `full-simulator-stationary.log`, `full-simulator-stationary.csv`, controller logs,
  `smpl-tests.log`, `smplh-tests.log`, native legacy snapshots and build logs.

Synthetic samples are stored separately as `synthetic-*`; completion evidence
above uses the new real camera sequence. Licensed model data stays local and
is not included in source archives.
