# Live SMPL/NLF playback

The live pipeline fits dense NLF observations to a fixed-shape SMPL model and
publishes fitted poses on ROS 2. The `SMPLNLF` mc_rtc global plugin receives
the latest pose and exposes it through the controller datastore. The MuJoCo
bridge uses the same frame for the passive human robot and the rendered mesh.

## Build and launch

Use a Linux superbuild with ROS 2 and Kinova support. Follow the
[root README](../README.md) for system dependencies. Supply an unpacked
Insta360 CameraSDK and a compatible private PANORAMICS checkout, including
its submodules, model assets, SO(3) live-viewer changes, and
`camera/insta360/streamer.cpp`. The superbuild selects the dependency revisions used by the live integration.

Run from the superbuild checkout with your camera, SDK, and virtual environment paths.

```sh
cmake --preset panoramics-live \
  -DPANORAMICS_ROOT="$PANORAMICS_ROOT" \
  -DINSTA360_SDK_ROOT="$INSTA360_SDK_ROOT"
cmake --build --preset panoramics-live
source "../install-panoramics/setup_mc_rtc.sh"
python3 -m venv "$VENV"
source "$VENV/bin/activate"
python -m pip install -r smpl_nlf/requirements.txt
```

The live preset uses sibling `src-panoramics`, `build-panoramics`, and
`install-panoramics` directories so the pinned live dependencies can coexist
with the regular workspace. To use your normal superbuild prefix, configure
your usual preset with `-DWITH_SMPL_NLF=ON -DWITH_ROS_SUPPORT=ON -DWITH_Kinova=ON
-DWITH_SMPLH_PLAYBACK=ON` and the camera paths above. For a ROS-only consumer
build, set `-DWITH_SMPL_NLF_CAMERA=OFF` to omit the SDK and streamer. Source
`setup_mc_rtc.sh` from the prefix you built. Use a producer Python environment
compatible with the sourced ROS distribution so it can import `rclpy`.
Follow the private PANORAMICS
setup for its live Python and GStreamer dependencies in the same environment,
and use a PyTorch build that supports the target CUDA device. The SDK remains
an external dependency. The streamer uses the SDK location configured at build
time, and needs OpenCV, FFmpeg, and the GStreamer tools and shared-memory plugin.
For Python development, install the package in the active environment with
`python -m pip install -e .`.

## Docker Compose

Use Docker Engine and Compose on an x86-64 Linux host. The image includes ROS 2 Jazzy,
MuJoCo, the Kinova SSM+PFL controller, the `SMPLNLF` plugin and its launcher.
Run Panoramics, the Insta360 streamer, and the Python fitter on the same host.
The image can be built without the private checkout, model weights, or SDK.

From the repository root, build the image and create the simulator log directory.

```sh
docker compose build
mkdir -p runs/simulator
```

On the host, set up Panoramics and its Python environment as above. Install
ROS 2 Jazzy with `rclpy` and `std_msgs`, and set up the
[launcher configuration below](#launcher-configuration). If you already have
the camera streamer from a host superbuild, put its `bin` directory on `PATH`.
You can also build just the streamer with the SDK, OpenCV and FFmpeg headers.

```sh
cmake -S smpl_nlf/camera -B build/compose-camera \
  -DCMAKE_BUILD_TYPE=Release \
  -DPANORAMICS_ROOT="$PANORAMICS_ROOT" -DINSTA360_SDK_ROOT="$INSTA360_SDK_ROOT"
cmake --build build/compose-camera
export PATH="$PWD/build/compose-camera:$PATH"
```

In the Panoramics Python environment, launch the camera and fitter with the
same ROS domain and topic as Compose.

```sh
source /opt/ros/jazzy/setup.bash
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=0
python -m smpl_nlf.run --producer-only --run-dir runs/producer --topic /smpl_nlf/pose
```

Once the launcher starts the producer, run the simulator from the repository
root in another terminal. It mounts the producer's staged cache read-only and
writes `simulator.log` and `simulator-status.json` under `runs/simulator`.
The container shares the host network and IPC namespaces for Fast DDS
localhost discovery and shared-memory transport.

```sh
HOST_UID="$(id -u)" HOST_GID="$(id -g)" docker compose up
```

The default simulator is headless. For a new camera run, choose a fresh
`--run-dir` and set `SMPL_NLF_DATA_DIR` to that directory when starting Compose.
The directory must contain `cache/human.xml`, `cache/smplh_cache.bin`,
`cache/live_identity.txt`, and the other cache assets. Use a staged cache with
paths relative to the XML so the mesh resolves inside the container. You can
start Compose with an existing staged cache while the camera is off. The ROS
consumer will wait for fresh poses with that cache identity. Set
`SMPL_NLF_RUNS_DIR` to use another existing log directory. If you change
`ROS_DOMAIN_ID` or set `SMPL_NLF_TOPIC` for Compose, use the same domain and
topic in the producer terminal.

On an X11 desktop with `xauth`, launch the MuJoCo viewer using a temporary
authority file for the current display.

```sh
xauth_file=$(mktemp)
xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$xauth_file" nmerge -
HOST_UID="$(id -u)" HOST_GID="$(id -g)" docker compose run --rm \
  -e DISPLAY -e XAUTHORITY=/tmp/host.Xauthority \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  -v "$xauth_file:/tmp/host.Xauthority:ro" \
  simulator smpl-nlf-live --simulator-only --cache /data/cache --run-root /runs \
  --topic "${SMPL_NLF_TOPIC:-/smpl_nlf/pose}"
rm -f "$xauth_file"
```

To exercise the file transport with a packet in the mounted directory, run
`docker compose run --rm simulator smpl-nlf-live --simulator-only --headless
--cache /data/cache --run-root /runs --packet /data/latest.bin`. The packet must
match the cache identity and satisfy the live timestamp checks.

## Launcher configuration

Save your reusable paths in `~/.config/smpl-nlf/live.yaml` (or
`$XDG_CONFIG_HOME/smpl-nlf/live.yaml`).

```yaml
panoramics_root: ~/work/PANORAMICS_PRIVATE
smpl_topology: ~/models/smpl/neutral.pkl
# producer_python: ~/.venvs/panoramics-smpl-live/bin/python
# placement: ~/calibration/kinova-camera.json
# run_root: ~/work/smpl-nlf-runs
```

By default, the launcher prepares a generic body with zero shape coefficients.
Supply a trusted local SMPL topology pickle whose vertex order matches the
checkpoint. The launcher generates a one-frame cache under
`$XDG_CACHE_HOME/smpl-nlf` (default `~/.cache/smpl-nlf`) and reuses it for
the same checkpoint and topology. For a custom body, set both `fit` and
`cache`. Relative paths in YAML are relative to the config file. You can
also set `smpl_checkpoint` and `camera_config` there. Command-line paths override YAML, and `--config FILE`
selects another YAML file. Set `producer_python` to use a dedicated
PANORAMICS interpreter while keeping the launcher in your current shell.

With the superbuild environment and Python venv active, launch from any
directory.

```sh
smpl-nlf-live
```

To use legacy YOLO person detection without the SO(3) T-pose step, run
`smpl-nlf-live --init-mode legacy`. The camera orientation comes from the
configured placement. SO(3) remains the default.

The launcher creates a new timestamped directory below `run_root`. By default
it uses `$XDG_STATE_HOME/smpl-nlf/runs` or `~/.local/state/smpl-nlf/runs`.
Use `--run-dir` to choose a specific new directory. The launcher stages a copy
of the cache. The shipped placement is an approximate tabletop example.

Use `--dry-run` to print the commands without creating a run directory,
`--headless` to omit both viewers, or `--max-frames 300` for a bounded run.
For a separate producer on the same machine, launch the consumer with
`--simulator-only --topic /smpl_nlf/pose --cache "$CACHE"` and set the producer's
`--live-topic` to the same topic. Both processes need the same ROS domain.
The cache must contain the producer's `live_identity.txt`. Use `--packet
"$PACKET"` with `--simulator-only` to replay a local packet file.

## Simulator and controller behavior

The live profile enables the installed `KinovaPositionSSMPFLController` with
the hard `ssmPfl` velocity damper. It measures separation between the passive
human’s 14 SMPL capsules and the Kinova module’s collision convexes using SCH.
It uses the installed Kinova scene, a 10 ms control period, and disables physical human contacts. The camera build defaults to 2560×1280 at 10 Mb/s.

The constraint measures 98 region/link pairs on each tick. The controller logs the query
duration as `SSMPFL_convex_query_seconds`. During a tracking gap the controller
keeps evaluating distances from the current Kinova state to the last accepted
human pose. It uses zero human velocity when no tracked velocity is available.
Under `constraints[].Geometry`, set `HumanRobot` and optionally map region names
to human convex names with `HumanConvexes`. `UseLastPose` allows a held pose
with zero human velocity. `MissingOrStale: hold` keeps the last robot command
when no pose is acquired or the age limit is exceeded. The shipped profile uses
`MissingOrStale: clear` for those cases. Invalid geometry or malformed tracking
status still holds the command. `Geometry.MaxSampleAgeSeconds` (5 s in the
shipped live profile) is measured from the
last valid pose. Before the first pose and after the last pose expires, Kinova
runs with its usual robot constraints and no human SSM+PFL rows. The human rows
reactivate when a valid pose arrives. At contact or overlap, valid convex
witnesses keep the PFL speed bound active with zero separation allowance.
The controller holds its last command if the contact normal is unavailable
or the QP fails.

The fitter publishes `std_msgs/msg/UInt8MultiArray` messages with best-effort,
volatile QoS and a queue depth of one. The payload is the versioned
`SMPLLV1` packet defined in `live_packet.py`. It carries session and sequence
IDs, source timing, validity, cache identity, 99 qpos values, and 6,890 posed
vertices. Timing uses the host monotonic clock, so run the publisher and
consumer on the same machine. Combined runs use a unique topic. The plugin
takes the topic from `SMPL_NLF_ROS_TOPIC`, which the launcher sets, and
receives messages on a background ROS executor. The simulator validates the
packet before applying it to the passive human. The Insta360 camera frames
continue to reach PANORAMICS over its GStreamer shared-memory stream.

Use the per-run producer and simulator status logs to inspect dropped
observations and accepted pose revisions.
Use the controller log to inspect active pairs, QP results, and hold reasons.

## Further workflows

- [Record a sequence, build a cache, calibrate placement, or run native replay checks](docs/REPLAY.md)
- [Validation results and test commands](docs/VALIDATION.md)
- [Camera latency benchmark and reproduction command](camera/BENCHMARK.md)

Controllers can read the tracked skeleton through
`realRobots().robot("human")`, including the `pelvis` frame. Read the
`mc_rtc::Configuration` at datastore key `SMPLHTracking::human` to check
`acquired`, `fresh`, `held`, `velocityValid`, `session`, `sequence`, and
`age` in seconds since the last valid live pose. Tracking status distinguishes a held pose from a fresh
measurement with zero velocity.
