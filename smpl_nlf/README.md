For the normal installed workspace and live launch command, see [NORMAL_WORKSPACE.md](NORMAL_WORKSPACE.md).

For a clean installation and the current launcher, see [Install and run SMPL/NLF](NORMAL_WORKSPACE.md).

# Dense NLF → SMPL fitting → recorded replay

This package lives in the isolated `panoramics-capsule-superbuild` worktree.
The corresponding native bridge changes live in `panoramics-capsule-mc-mujoco`.
The shared PANORAMICS checkout, camera implementation, tracking defaults,
controller configurations and installs are left untouched.

Set the paths for your installation:

```sh
export PANORAMICS=${PANORAMICS_ROOT}
export INTEGRATION=${SUPERBUILD}
export BRIDGE=${SOURCE_ROOT}/mc_mujoco
export PYTHONPATH="$INTEGRATION"
export NLF_SMPL_CHECKPOINT="$PANORAMICS/models/pano2kinematics/nlf/nlf_l_multi_0.3.2.torchscript"
export SMPL_TOPOLOGY=${SUPERBUILD}/datasets/smplh/SMPLH_FEMALE.pkl
export RESULT=${SUPERBUILD}/datasets/panoramics-smpl/validation
export PYTHON=python
```

A fresh fitting environment can be installed with Python 3.12:

```sh
python3 -m venv /tmp/smpl-fitting
/tmp/smpl-fitting/bin/pip install -r "$INTEGRATION/smpl_nlf/requirements.txt"
```

Recording also needs the PANORAMICS dependencies from its existing lockfile,
system PyGObject/GStreamer bindings and the repository's local `libgstshm.so`.
The validation environment uses a dedicated venv and reads the already installed
PANORAMICS and playback dependency directories through a `.pth` file; it does
not install into or modify either environment. `requirements.txt` pins the
fitting and validation packages. The platformdirs pin is for clean installs;
it is not imported by the exercised PyTorch adapter.

Start the camera with its normal launcher or a separate streamer socket. For
Insta360, load `insta_gst_env()` from `scripts/panoramics_launcher.py` when
starting `build/insta360/insta360_streamer --socket /tmp/panoramics_smpl_bgr.sock`.
The recording wrapper automatically includes the repository's GStreamer plugin
path. Stand back with torso/arms visible and briefly hold a T-pose for SO(3)
initialization.

```sh
cd "$PANORAMICS"
"$PYTHON" -m smpl_nlf.record --smpl-output \
  --panoramics-root "$PANORAMICS" --smpl-checkpoint "$NLF_SMPL_CHECKPOINT" \
  --config configs/runtime/panoramics_nlf_s.yaml --init-mode so3 --no-rtosim \
  --live --shm-socket /tmp/panoramics_smpl_bgr.sock --device cuda:0 \
  --max-frames 96 --output-root "$RESULT/new-recording"

"$PYTHON" -m smpl_nlf.fit --recording "$RESULT/new-recording" \
  --checkpoint "$NLF_SMPL_CHECKPOINT" --topology "$SMPL_TOPOLOGY" \
  --placement ${SUPERBUILD}/datasets/panoramics-smpl/placement.json --device cuda:0 --output "$RESULT/new-fit"

"$PYTHON" -m smpl_nlf.playback --fit "$RESULT/new-fit" --output "$RESULT/new-cache"
"$PYTHON" -m smpl_nlf.scene \
  --robot ${PREFIX}/share/mc_mujoco/kinova_gen3/gen3.xml \
  --cache "$RESULT/new-cache" --output "$RESULT/new-scene.xml"

MUJOCO_GL=egl "$PYTHON" -m smpl_nlf.validate --recording "$RESULT/new-recording" \
  --fit "$RESULT/new-fit" --cache "$RESULT/new-cache" --scene "$RESULT/new-scene.xml" \
  --output "$RESULT/new-validation" --render
```

The default live placement is `smpl_nlf/kinova_camera_placement.example.json`:

```json
{"camera_in_kinova_base": {"position_m": [0.8, 0.0, 0.15], "rpy_deg": [0, 0, 0]}}
```

The camera center is expressed in metres from the Kinova base. Kinova +X is
the direction of the home arm. At zero roll/pitch/yaw, the physical ERP center
ray points +X, image right points -Y, and image down points -Z. Roll, pitch,
and yaw are degrees around the Kinova X, Y, and Z axes, composed as
`Rz(yaw) Ry(pitch) Rx(roll)` before that level-camera orientation. The 360
camera sees all directions, but its ERP pixel axes still need this orientation.
The default pose is an **estimate** of a camera on the table in front of the
robot. Edit the JSON with measured values to locate it accurately. `smpl_nlf.run`
accepts `--placement FILE` to select another pose. Its MuJoCo view shows a
yellow camera center and red/green/blue C0 axes; the marker has no collisions.

Older placement JSON contains `R_simulation_from_C0` (a proper rotation) and
`initial_torso_position_m` (the first fitted pelvis's scene position). Without
`t_simulation_from_C0_m`, it anchors that first pelvis instead of the camera.
A calibrated older placement supplies `t_simulation_from_C0_m`, the camera
center in scene metres. Both fixed-pose forms place the human from the camera
position starting with the first valid frame.
The offline fit contains
no MuJoCo identifiers or simulation clocks: timestamps are source seconds,
pose vectors are radians, positions are metres, and one shape vector applies
to the track. Live-source timestamps measure frame reception, not exposure.
Uncertainty values retain the NLF score convention; they are not metres.

Query order is existing tracking markers, existing 192 support points, 6,890
SMPL vertices, and 24 regressor-defined canonical SMPL joint centres. The
existing tracking arrays retain their 212-element order. Dense arrays get
separate names and are rotated to C0 exactly once. Adding points can change
NLF's absolute reconstruction numerically; it does not promise bitwise equality
with a separate 212-query inference. Omitting `--smpl-output` uses the original
pipeline. Existing sparse recordings are explicitly rejected as fitting input.

The topology adapter accepts a trusted local licensed model pickle only after
all 189 shared body pose-blendshape channels match by vertex index. The tested
female SMPL-H topology passes this check; matching vertex counts alone never
suffice. No licensed model is redistributed by this package.

## Native validation and replay

```sh
cmake -S "$INTEGRATION/smpl_nlf" -B ${BUILD_ROOT}/smpl-native \
  -DCMAKE_PREFIX_PATH=${PREFIX} \
  -DMC_MUJOCO_SOURCE_DIR="$BRIDGE/src" \
  -DMUJOCO_INCLUDE_DIR=${VENV}/lib/python3.12/site-packages/mujoco/include \
  -DMUJOCO_LIBRARY=${VENV}/lib/python3.12/site-packages/mujoco/libmujoco.so.3.5.0
cmake --build ${BUILD_ROOT}/smpl-native -j2

SMPLH_CACHE="$RESULT/new-cache" SMPLH_ROBOT_GROUP=3 SMPLH_DISTANCE_EVERY=1 \
SMPLH_DISTANCE_MODE=fcl SMPL_VALIDATION_DISTANCES="$RESULT/new-validation/capsule-pairs.csv" \
  ${BUILD_ROOT}/smpl-native/smpl_native_smoke "$RESULT/new-scene.xml" \
  "$RESULT/new-validation/all-frames-schedule.txt"
```

`native_smoke` uses the actual bridge and distance worker with the installed
Kinova MJCF. Robot state remains fixed and human contacts are disabled. It
checks source-frame identity, finite distances, closest-point consistency,
unavailable gaps and reset. Add `SMPL_DISTANCE_GEOMETRY=mesh` for triangle-mesh
comparison; exact mesh queries are much slower. A schedule is plain text:
`elapsed_source_seconds expected_frame expected_available`, one row per sample.
The synthetic default schedule is only for `smpl_nlf.sample` fixtures.

SMPL cache version 2 uses magic `SMPLC2\0\0`, 24 joints, 99 qpos values,
source timestamps and validity. Quaternions are `wxyz`. The filename remains
`smplh_cache.bin` solely for bridge discovery compatibility; the body model
and format are identified by the header. Existing `SMPLHC1\0` caches retain
52-joint/211-qpos interpretation and FPS playback. SMPL uses zero-order hold,
turns held mesh amber/translucent, hides the surface before any valid source pose,
and returns `Snapshot.ready=false` during missing observations. Reset selects
the first source observation. SMPL does not loop implicitly.

For the full simulator, configure/build the bridge with dedicated paths:

```sh
cmake -S "$BRIDGE" -B ${BUILD_ROOT}/mc_mujoco \
  -DCMAKE_INSTALL_PREFIX=/tmp/panoramics-smpl-install \
  -DMC_MUJOCO_USER_DESTINATION="$RESULT/mc_mujoco" \
  -DCMAKE_PREFIX_PATH=${PREFIX} \
  -DMUJOCO_ROOT_DIR=${BUILD_ROOT}/superbuild/extensions/mujoco/mujoco-3.5.0 \
  -DCLI11_DIR=${BUILD_ROOT}/mc_mujoco/_deps/cli11_proj-build
cmake --build ${BUILD_ROOT}/mc_mujoco -j2
SMPL_STATIONARY_ROBOT=1 SMPLH_CACHE="$RESULT/camera-cache" SMPLH_CONTACT_MODE=off SMPLH_ROBOT_GROUP=3 \
  ${BUILD_ROOT}/mc_mujoco/src/mc_mujoco --sync --without-mc-rtc-gui \
  -f "$RESULT/mc_rtc.yaml"
```

Set `SMPL_STATIONARY_ROBOT=1` to restore the seven Kinova joint positions and
zero their velocities before and after every physics step.

Use a dedicated `mc_rtc.yaml` with `Enabled: KinovaPositionSSMPFLController`,
plugins disabled, the GUI server disabled, and an isolated log directory.
Use the dedicated `mc_mujoco/` configuration.
Do not copy these settings over an active session's configuration. The bridge
claims `HumanRobotDistance::Provider` and rejects an existing conflicting
provider or an unowned pre-existing snapshot. Without a cache it does not
publish a distance snapshot. `capsules.npz` exports posed endpoints, radii, region names, source timestamps
and validity without simulator identifiers. The fitting layer and capsule definitions remain
independent of robot-state acquisition; a real-robot adapter still needs
calibrated placement and controller-consistent robot geometry/state.

## Tests and evidence

```sh
"$PYTHON" -m unittest smpl_nlf.test_pipeline -v
"$PYTHON" -m unittest discover -s "$INTEGRATION/tests" -p 'test_smplh*.py' -v
```

Actual new recording: `$RESULT/camera-recording-02`; fitted output:
`camera-fit/fit.npz`; replay cache: `camera-cache/`; preview:
`replay-first-frame.png`; measured metrics: `sequence-metrics.json`.
Synthetic fixtures are separately labelled under `synthetic-*` and do not
substitute for the real camera validation. See `VALIDATION.md` for results and
limits. Geometric plausibility does not establish protective body coverage.

## Live fitted-pose streaming

`smpl_nlf.live` connects the same dense camera pipeline to mc_mujoco. It uses
one fixed shape from `--live-shape-fit` (the previously fitted subject), fits
pose/translation with three iterations, and keeps only the latest queued
observation. This avoids a growing inference/fitting backlog. A different
subject needs a new shape fit and matching cache.

The source callback hands off tangent observations with the same C0 rotation
used by recording; the worker applies that rotation once. The default
camera-in-Kinova pose gives the scene translation directly. Legacy placement
without a camera translation anchors the first valid pelvis. Fitted positions
remain in metres.

To localize a fixed camera, record at least four distinct scene landmarks with
known 3D coordinates in the MuJoCo scene frame (the Kinova base is the origin)
and click their pixel centers in a **physical, unrectified ERP** frame. Use
points spread across the image and at different depths. The 2560×1280 stream
requires those dimensions in the landmark file; a saved 3840×1920 frame uses
3840 and 1920. Example input:

```json
{
  "image_width": 2560,
  "image_height": 1280,
  "landmarks": [
    {"pixel_xy": [1200, 630], "scene_xyz_m": [0, 0, 0.15643]},
    {"pixel_xy": [1300, 690], "scene_xyz_m": [0.2, 0, 0.4]}
  ]
}
```

These example numbers are placeholders; supply at least four measured pairs.
Keep the robot still while capturing a frame. Then run:

```sh
"$PYTHON" -m smpl_nlf.localize_camera --landmarks landmarks.json \
  --placement smpl_nlf/kinova_camera_placement.example.json \
  --output datasets/panoramics-smpl/placement-calibrated.json
```

Inspect `rms_angular_error_deg`, `max_angular_error_deg`, and the camera center
before running `python -m smpl_nlf.run --placement
datasets/panoramics-smpl/placement-calibrated.json`. A poor
fit indicates wrong correspondences, scene coordinates, image dimensions, or
stitching errors. This calibration is specific to the camera's physical mount.

Create a dedicated cache using `smpl_nlf.playback` and start the producer:

```sh
"$PYTHON" -m smpl_nlf.playback --fit "$RESULT/camera-fit" \
  --output ${SUPERBUILD}/datasets/panoramics-smpl/live/cache
"$PYTHON" -m smpl_nlf.live \
  --live-shape-fit "$RESULT/camera-fit" --live-cache ${SUPERBUILD}/datasets/panoramics-smpl/live/cache \
  --live-placement ${SUPERBUILD}/datasets/panoramics-smpl/placement.json --live-packet ${SUPERBUILD}/datasets/panoramics-smpl/live/latest.bin \
  --panoramics-root "$PANORAMICS" --smpl-checkpoint "$NLF_SMPL_CHECKPOINT" \
  --smpl-output --config "$PANORAMICS/configs/runtime/panoramics_nlf_s.yaml" \
  --init-mode so3 --no-rtosim --live --shm-socket /tmp/panoramics_smpl_live_bgr.sock \
  --device cuda:0 --output-root ${SUPERBUILD}/datasets/panoramics-smpl/live/observations
```

Start the task-owned Insta360 stream on that socket as described above. Briefly
hold a T-pose for initialization, then move naturally. The producer creates
`live_identity.txt` in the cache before loading the camera pipeline. Once that
file exists, launch the visible simulator:

```sh
SMPL_STATIONARY_ROBOT=1 SMPLH_CACHE=${SUPERBUILD}/datasets/panoramics-smpl/live/cache \
SMPL_LIVE_PATH=${SUPERBUILD}/datasets/panoramics-smpl/live/latest.bin SMPL_LIVE_TIMEOUT_S=0.5 \
SMPL_LIVE_STATUS_PATH=${SUPERBUILD}/datasets/panoramics-smpl/live/simulator-status.json \
SMPLH_CONTACT_MODE=off SMPLH_ROBOT_GROUP=3 SMPLH_DISTANCE_MODE=sch_approx \
  ${BUILD_ROOT}/mc_mujoco/src/mc_mujoco --sync --without-mc-rtc-gui \
  -f "$RESULT/mc_rtc.yaml"
```

Live packets use a versioned fixed-size little-endian header, a session ID,
sequence number, source timestamp, source receive monotonic time, validity,
SHA256 cache identity, 99 qpos values and 6,890 posed vertices. They are published
with an atomic rename; the simulation thread polls for complete new packets
without waiting for a producer. The identity binds topology and fixed shape;
malformed, mismatched, out-of-order and nonfinite valid packets are rejected.

The mesh, skeleton, capsules and distance input switch together to each new
accepted live pose. Invalid observations and receive-time expiry make snapshots
unavailable and turn the held mesh amber. With no received pose the surface is
hidden. Producer restarts have distinct session IDs. Live input uses source
receive freshness and does not depend on the simulator clock or replay cursor.
`latest.producer.jsonl` records fit cost, source age, residuals and dropped
observations; `simulator-status.json` reports accepted sequence/revision,
freshness and snapshot readiness. Human capsule velocities use finite differences of consecutive valid source-time
body positions and rotations. First/gap/invalid frames leave velocity unavailable.

Run the cross-language transport and fixed-shape geometry checks with:

```sh
cmake --build ${BUILD_ROOT}/smpl-native -j2
"$PYTHON" -m unittest smpl_nlf.test_live -v
```

In live mode, sustained rejected predictions trigger the existing YOLO recovery
path after `target_recover_bad_frames`, even when moderate uncertainty would
otherwise leave the tracker holding indefinitely. This does not relax pose
acceptance checks or change ordinary recording/playback defaults. The visible
camera preview can be enabled with `--display`.

For a producer restart within the same uninterrupted, unmoved camera session,
add `--live-resume-initialization /path/to/accepted/run_manifest.json`. The
wrapper validates the prior accepted SO(3) rotation and matching stream socket
and image dimensions, reuses that rotation, and detects the current target
with cubemap YOLO without requiring another T-pose. Use a new output directory.
Omit this option after moving/reconnecting the camera, or for a fresh camera
orientation initialization. The active run used:
`--live-resume-initialization ${SUPERBUILD}/datasets/panoramics-smpl/live/observations/run_manifest.json`
and writes `observations-resumed/` with output in `producer-resumed.log`.

See `LIVE_STATUS.md` for actual camera-to-GUI verification and measured
concurrent live latency. `simulator-observed.jsonl` contains sampled matching
pose revisions and available/unavailable distance snapshots.

See `SSMPFL_RUN.md` for running the live stream with Kinova SSM/PFL instead of
the stationary hold demo, including dedicated controller GUI endpoints.


Live tracking gaps now retain the last valid human pose at full opacity,
including an invalid first packet after a producer restart. Only an accepted
valid pose advances the geometry revision. The mesh and capsules stay at that
pose while display-only distance queries continue against the robot's current
simulator state. The GUI labels this pose HELD and colors the held display amber.
Controller snapshots remain unavailable for stale/invalid motion; no held
observation is relabelled as fresh tracking. This removes geometry/display
popping without bypassing SSM/PFL's unavailable-input pause.


## Use held human geometry for SSM/PFL control

For the requested simulation behavior, add `SMPL_LIVE_HOLD_FOR_CONTROL=1` to
the mc_mujoco environment. The active session also uses
`SMPL_LIVE_TIMEOUT_S=5`. After the first accepted human pose, invalid/missing
observations freeze that model and supply zero modeled human velocity to the
controller while distance queries continue against current robot state. The
last completed distance query also remains usable during the brief asynchronous
handoff to a newer mesh; its modeled human velocity is zero until the new
query completes. The controller's sample-age and robot-witness checks still
apply to that query. The source remains marked stale; ordinary geometry and
solver guards still apply. Omitting the flag retains the default stale-input
pause.
See `CONTROL_HOLD.md` for the verified six-second-gap/QP test and assumptions.
