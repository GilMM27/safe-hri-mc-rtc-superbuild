# Live SMPL/NLF playback

The live pipeline fits dense NLF observations to a fixed-shape SMPL model and
publishes fitted poses on ROS 2. The `SMPLNLF` mc_rtc global plugin receives
the latest pose and exposes it through the controller datastore. The MuJoCo
bridge uses the same frame for the passive human robot and the rendered mesh.

## Build and launch

### 1. Prepare Ubuntu and the camera

These commands use Ubuntu 24.04, ROS 2 Jazzy, and the system Python 3.12.
Follow the [superbuild bootstrap guide](../README.md#installing-the-requirements-bootstrapping)
and [install ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).
Install the camera build and runtime dependencies:

```sh
sudo apt install python3-venv python3-gi python3-gst-1.0 \
  gir1.2-gst-plugins-base-1.0 gstreamer1.0-tools gstreamer1.0-plugins-bad \
  libopencv-dev libavcodec-dev libavformat-dev libavutil-dev libswscale-dev
```

Clone the compatible private PANORAMICS branch (`feature/so3-live-viewer`
for this setup), initialize its submodules with
`git submodule update --init --recursive`, and install its model assets.
Set these paths to the checkout containing `camera/insta360/streamer.cpp`
and the unpacked Insta360 CameraSDK:

```sh
export PANORAMICS_ROOT="$HOME/PANORAMICS_PRIVATE"
export INSTA360_SDK_ROOT="/absolute/path/to/CameraSDK"
```

If `lsusb` shows the Insta360 as `2e1a:0002` but the SDK cannot open it,
grant camera access to the `plugdev` group. Confirm your user is in this
group with `id -nG`. If you add the group with
`sudo usermod -aG plugdev "$USER"`, sign out and back in.

```sh
printf '%s\n' 'SUBSYSTEM=="usb", ENV{DEVTYPE}=="usb_device", ATTR{idVendor}=="2e1a", ATTR{idProduct}=="0002", GROUP="plugdev", MODE="0660"' \
  | sudo tee /etc/udev/rules.d/70-insta360.rules
sudo udevadm control --reload-rules
```

Unplug and reconnect the camera after installing the rule. If the camera
still does not enumerate, check its USB mode and use a cable that supports data.

### 2. Install into the normal superbuild prefix

Run from the superbuild checkout. The preset installs to the sibling
`../install` directory.

```sh
source /opt/ros/jazzy/setup.bash
cmake --preset release-notests \
  -DWITH_SMPL_NLF=ON -DWITH_SMPLH_PLAYBACK=ON \
  -DWITH_ROS_SUPPORT=ON -DWITH_Kinova=ON \
  -DPANORAMICS_ROOT="$PANORAMICS_ROOT" \
  -DINSTA360_SDK_ROOT="$INSTA360_SDK_ROOT"
cmake --build --preset release-notests
source ../install/setup_mc_rtc.sh
```

If the native build fails because system pip is externally managed and
SpaceVecAlg cannot find `eigen/eigen.pxd`, install the Eigen bindings into
the native prefix and resume the build:

```sh
PIP_TARGET="$(realpath ../install)/lib/python3.12/site-packages" PIP_NO_DEPS=1 \
  cmake --build ../build/Eigen3ToPython --target install
cmake --build --preset release-notests
source ../install/setup_mc_rtc.sh
```

For a ROS-only consumer, configure with `-DWITH_SMPL_NLF_CAMERA=OFF` to omit the
SDK and streamer.

### 3. Install the producer Python environment

Create the venv with the system Python so it can use the ROS bindings and
Ubuntu's GStreamer Python packages. If you already have a Python 3.12 venv,
you can reuse it. If that venv was created without system packages and
`import gi` fails, set `include-system-site-packages = true` in its
`pyvenv.cfg`.

```sh
/usr/bin/python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install '.[live]'
```

The `live` extra installs the Panoramics Python dependencies, including
the OpenCV viewer, WebRTC imports, and tracker association library.
Use a PyTorch build that supports your GPU. Before launching, check ROS,
CUDA, GStreamer, and the actual Panoramics runner import:

```sh
python -c 'import rclpy; from std_msgs.msg import UInt8MultiArray'
(cd "$PANORAMICS_ROOT" && python scripts/check_python.py --live --cuda)
PYTHONPATH="$PANORAMICS_ROOT/deps/pano2kinematics${PYTHONPATH:+:$PYTHONPATH}" \
  python -c 'from pano2kinematics.methods.v2 import runner'
```

### 4. Launch from a desktop terminal

For a fresh setup, get the neutral SMPL topology from the
[official SMPL site](https://smpl.is.tue.mpg.de/) and point the launcher at
the trusted local pickle. The launcher builds and saves the generic fit
and cache on the first run.

```sh
smpl-nlf-live --panoramics-root "$PANORAMICS_ROOT" \
  --producer-python "$VIRTUAL_ENV/bin/python" \
  --smpl-topology "$HOME/models/smpl/neutral.pkl"
```

To reuse an existing live body, pass `--fit "$FIT" --cache "$CACHE"` in
place of `--smpl-topology`. Use a matching fit and cache from the live
pipeline and the checkpoint that generated them. An AMASS playback cache
such as `drink/` is a separate asset. See
[launcher configuration](#launcher-configuration) to save these paths.

Add `--dry-run` to check inputs and print the commands. If the simulator
opens without the Panoramics window, check `producer.log` in the newest run
directory. If the camera fails before the stream is ready, check `camera.log`
in the same directory. The default location is
`~/.local/state/smpl-nlf/runs/`.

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
