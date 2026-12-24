# Live SMPL/NLF playback

The live pipeline fits dense NLF observations to a fixed-shape SMPL model and
streams fitted poses to MuJoCo for Kinova SSM+PFL playback.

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
cmake --preset smpl-nlf \
  -DPANORAMICS_ROOT="$PANORAMICS_ROOT" \
  -DINSTA360_SDK_ROOT="$INSTA360_SDK_ROOT"
cmake --build --preset smpl-nlf
source ../install/setup_mc_rtc.sh
```

If the native build fails because system pip is externally managed and
SpaceVecAlg cannot find `eigen/eigen.pxd`, install the Eigen bindings into
the native prefix and resume the build:

```sh
PIP_TARGET="$(realpath ../install)/lib/python3.12/site-packages" PIP_NO_DEPS=1 \
  cmake --build ../build/Eigen3ToPython --target install
cmake --build --preset smpl-nlf
source ../install/setup_mc_rtc.sh
```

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

Pass a trusted neutral SMPL topology pickle with `--smpl-topology` to
generate a generic body. To use a custom body, pass both `--fit` and `--cache`
from the [record and replay guide](docs/REPLAY.md).
An AMASS playback cache such as `drink/` is a separate asset.

```sh
smpl-nlf-live --panoramics-root "$PANORAMICS_ROOT" \
  --producer-python "$VIRTUAL_ENV/bin/python" \
  --smpl-topology "$HOME/models/smpl/neutral.pkl"
```

See [launcher configuration](#launcher-configuration) to save these paths.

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

mc_rtc loads your Kinova controller settings from
`~/.config/mc_rtc/controllers/KinovaPositionSSMPFLController.yaml`. To enable native live separation, merge the `SSMPFL` and `robots` sections from
[the example controller YAML](config/kinova_controller.yaml) into your user file. Installed controller defaults apply to settings
you leave out.

With the superbuild environment and Python venv active, launch from any
directory.

```sh
smpl-nlf-live
```

For the physical Kinova, stop any existing `mc_kortex` or MuJoCo session,
verify the camera placement relative to the physical robot base, and start
with the arm stationary and its workspace clear. Use:

```sh
smpl-nlf-live --hardware --dry-run
smpl-nlf-live --hardware
```

The hardware launcher runs `mc_kortex` at 1 kHz and opens a separate MuJoCo
viewer connected to its GUI server. It uses the Kinova connection settings
from the user's `mc_rtc.yaml`, and loads the passive SMPL-H model in the hardware controller.
The viewer mirrors measured joint positions and displays live SMPL geometry.
Use `smpl-nlf-live --hardware --no-mujoco` to run hardware control and the
vision pipeline without starting the MuJoCo viewer. In this mode, `mc_rtc_gui`
connects using its default local IPC configuration.
The hardware controller starts alongside the vision pipeline and holds its
current command until a user supplies a position target. Before the first valid
pose, the human constraint rows are inactive. After acquisition, command updates
pause if the last valid pose exceeds `SSMPFL.MaxSampleAgeSeconds` in the controller
configuration. Invalid packets retain the last valid pose until
that deadline, with unavailable human velocity treated as zero. The application
still requires physical validation of camera alignment and loop timing.

Enable the optional live human Kalman estimator in the per-user controller YAML:

```yaml
SSMPFL:
  HumanKalmanFilter:
    Enabled: true
    RootPositionStdM: 0.02
    JointOrientationStdRad: 0.08
    RootAccelerationNoiseDensity: 0.25
    JointAngularAccelerationNoiseDensity: 4.0
```

The estimator uses a constant-velocity model with continuous white acceleration noise
(densities in m²/s³ and rad²/s³). It filters the collision model pose and velocity at
camera sample times, using separate SO(3) error covariances for each joint.
The SMPL-NLF plugin owns the estimator for hardware and simulation. With the
filter enabled, MuJoCo displays the filtered pose using the body capsules
and uses the same estimated pose for controller geometry.

To use legacy YOLO person detection without the SO(3) T-pose step, run
`smpl-nlf-live --init-mode legacy`. The camera orientation comes from the
configured placement. SO(3) remains the default.

The launcher creates a new timestamped directory below `run_root`. By default
it uses `$XDG_STATE_HOME/smpl-nlf/runs` or `~/.local/state/smpl-nlf/runs`.
Use `--run-dir` to choose a specific new directory. The launcher stages a copy
of the cache. The shipped placement is an approximate tabletop example.

For an alternate camera resolution, set `erp.width` and `erp.height` in a
camera profile and pass it with `--camera-config`. Pass a streamer built for
those dimensions with `--camera-streamer`.

Use `--dry-run` to print the commands without creating a run directory,
`--headless` to omit both viewers, or `--max-frames 300` for a bounded run.
For an external producer use `--simulator-only --topic "$TOPIC"` and supply
its matching cache in YAML or via `--cache`. That cache must have the producer's
`live_identity.txt`.

## Simulator and controller behavior

The live profile enables the installed `KinovaPositionSSMPFLController` with
the position-level `ssmPfl` constraint. With the example user configuration,
the constraint measures separation between the passive human’s 14 SMPL
capsules and the Kinova module’s collision convexes using SCH.
It uses the installed Kinova scene, a 10 ms control period, and disables physical human contacts. The camera build defaults to 2560×1280 at 10 Mb/s.

The constraint measures 98 region/link pairs on each tick. The controller logs
the query duration as `SSMPFL_convex_query_seconds`. During a tracking gap the controller
keeps evaluating distances from the current Kinova state to the last accepted
human pose. It uses zero human velocity when no tracked velocity is available.
`SSMPFL.MaxSampleAgeSeconds` (5 s in the example user configuration) is measured from the
last valid pose. Before the first pose and after the last pose expires, Kinova
runs with its usual robot constraints and no human SSM+PFL rows. The human rows
reactivate when a valid pose arrives. The controller holds its last command
if a tracked pair touches or overlaps or if the QP fails.

The launcher and direct producer can set `--live-max-fit-residual-m` to
a finite positive value appropriate to their validation.

The producer keeps the latest queued observation and publishes each fitted
pose directly on a ROS 2 topic using best-effort QoS with queue depth one.
The launcher loads the required SMPLNLF plugin and prints the topic name.
Use `--topic` to specify a topic for the producer and subscriber.
Each message carries session and sequence IDs,
a source receive timestamp, validity, cache identity, 99 qpos values, and
6,890 posed vertices. The plugin receives ROS 2 messages in the background and makes the latest
packet available to the simulator through the mc_rtc datastore. The simulator checks packet
identity, ordering, and freshness. Use the per-run producer and simulator
status logs to inspect dropped observations and accepted pose revisions.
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
