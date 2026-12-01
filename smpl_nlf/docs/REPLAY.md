# Record and replay SMPL/NLF

See the [live setup guide](../README.md) for build prerequisites. Use the workflow
below to generate the fixed-shape fit and playback cache consumed by the launcher.

## Record and fit

Run from the superbuild checkout with the virtual environment from the live
guide active. Set `PANORAMICS_ROOT`, `SMPL_TOPOLOGY`, and `VENV` to your local
checkout, licensed model, and virtual environment. The paths below assume
the default live preset directories.

```sh
export PANORAMICS=${PANORAMICS_ROOT}
export SUPERBUILD="$PWD"
export PREFIX="$SUPERBUILD/../install-panoramics"
export BUILD_ROOT="$SUPERBUILD/../build-panoramics"
export BRIDGE="$SUPERBUILD/../src-panoramics/mc_mujoco"
export PYTHONPATH="$SUPERBUILD${PYTHONPATH:+:$PYTHONPATH}"
export NLF_SMPL_CHECKPOINT="$PANORAMICS/models/pano2kinematics/nlf/nlf_l_multi_0.3.2.torchscript"
export RESULT=${SUPERBUILD}/datasets/panoramics-smpl/validation
export PYTHON="$VENV/bin/python"
```

Recording also needs the PANORAMICS dependencies from its existing lockfile,
system PyGObject/GStreamer bindings and the repository's local `libgstshm.so`.

Start the camera with its normal launcher or a separate streamer socket. For
Insta360, load `insta_gst_env()` from `scripts/panoramics_launcher.py` when
starting `build/insta360/insta360_streamer --socket /tmp/panoramics_smpl_bgr.sock`.
The recording wrapper automatically includes the repository's GStreamer plugin
path. Stand back with torso/arms visible and briefly hold a T-pose for SO(3)
initialization.

```sh
"$PYTHON" -m smpl_nlf.record --smpl-output \
  --panoramics-root "$PANORAMICS" --smpl-checkpoint "$NLF_SMPL_CHECKPOINT" \
  --config "$PANORAMICS/configs/runtime/panoramics_nlf_s.yaml" --init-mode so3 --no-rtosim \
  --live --shm-socket /tmp/panoramics_smpl_bgr.sock --device cuda:0 \
  --max-frames 96 --output-root "$RESULT/new-recording"

"$PYTHON" -m smpl_nlf.fit --recording "$RESULT/new-recording" \
  --checkpoint "$NLF_SMPL_CHECKPOINT" --topology "$SMPL_TOPOLOGY" \
  --placement "$SUPERBUILD/smpl_nlf/config/kinova_camera_placement.example.json" \
  --device cuda:0 --output "$RESULT/new-fit"

"$PYTHON" -m smpl_nlf.playback --fit "$RESULT/new-fit" --output "$RESULT/new-cache"
"$PYTHON" -m smpl_nlf.scene \
  --robot "$PREFIX/share/mc_mujoco/kinova_gen3/gen3.xml" \
  --cache "$RESULT/new-cache" --output "$RESULT/new-scene.xml"

MUJOCO_GL=egl "$PYTHON" -m smpl_nlf.validate --recording "$RESULT/new-recording" \
  --fit "$RESULT/new-fit" --cache "$RESULT/new-cache" --scene "$RESULT/new-scene.xml" \
  --output "$RESULT/new-validation" --render
```

## Camera placement

The default live placement is `smpl_nlf/config/kinova_camera_placement.example.json`:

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
Keep the robot still while capturing a frame. Then run the calibration command.

```sh
"$PYTHON" -m smpl_nlf.localize_camera --landmarks landmarks.json \
  --placement smpl_nlf/config/kinova_camera_placement.example.json \
  --output datasets/panoramics-smpl/placement-calibrated.json
```

Inspect `rms_angular_error_deg`, `max_angular_error_deg`, and the camera center
before running `python -m smpl_nlf.run --placement
datasets/panoramics-smpl/placement-calibrated.json`. A poor
fit indicates wrong correspondences, scene coordinates, image dimensions, or
stitching errors. This calibration is specific to the camera's physical mount.

## Native replay checks

```sh
cmake -S "$SUPERBUILD/smpl_nlf" -B "$BUILD_ROOT/smpl-native" \
  -DCMAKE_PREFIX_PATH="$PREFIX" \
  -DMC_MUJOCO_SOURCE_DIR="$BRIDGE/src" \
  -DMUJOCO_INCLUDE_DIR=${VENV}/lib/python3.12/site-packages/mujoco/include \
  -DMUJOCO_LIBRARY=${VENV}/lib/python3.12/site-packages/mujoco/libmujoco.so.3.5.0
cmake --build "$BUILD_ROOT/smpl-native" -j2

SMPLH_CACHE="$RESULT/new-cache" SMPLH_ROBOT_GROUP=3 SMPLH_DISTANCE_EVERY=1 \
SMPLH_DISTANCE_MODE=fcl SMPL_VALIDATION_DISTANCES="$RESULT/new-validation/capsule-pairs.csv" \
  "$BUILD_ROOT/smpl-native/smpl_native_smoke" "$RESULT/new-scene.xml" \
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
hides the surface before any valid source pose, and returns
`Snapshot.ready=false` during missing replay observations. Reset selects
the first source observation. SMPL does not loop implicitly.

## Resume a live producer

For a producer restart within the same uninterrupted, unmoved camera session,
pass `--resume-initialization /path/to/accepted/run_manifest.json` to
`smpl-nlf-live`. The
wrapper validates the prior accepted SO(3) rotation and matching stream socket
and image dimensions, reuses that rotation, and detects the current target
with cubemap YOLO without requiring another T-pose. Use a new output directory.
Omit this option after moving/reconnecting the camera, or for a fresh camera
orientation initialization.
