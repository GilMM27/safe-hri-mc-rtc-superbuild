# Direct NLF human tracking

The desktop pipeline fits the articulated `human_description` skeleton to NLF
landmarks. The desktop launcher clips the stock head and torso convex hulls into
ISO/TS 15066 body regions, retaining the stock pelvis, limb, wrist, hand and foot
geometry. It generates the SCH hull files and MuJoCo meshes from the same
vertices, with both using the parent link collision transform.

Edit the NLF regional force and stiffness parameters under
`constraints[].Regions` in the `ssmPfl` entry in
`~/.config/mc_rtc/controllers/KinovaPositionSSMPFLController.yaml`.
The shipped [kinova_live.yaml](config/kinova_live.yaml) supplies defaults
for new installations. The local region table replaces the entire default
table, and the launcher checks it against the hull mapping.
Face, skull/forehead, front neck and feet have zero PFL allowance and remain in
the distance constraints with a 0.05 m separation margin. Rear neck and the
other Annex A regions use the quasi-static force and stiffness values from
[ISO/TS 15066:2016 Tables A.2 and A.3](https://www.diag.uniroma1.it/~deluca/pHRI_elective/ISO_TS_15066_2016_en.pdf#page=30).
The front-neck hull includes the larynx. The feet use a project-specific
zero-force setting.

The SMPLNLF plugin applies the Kalman filter to the fitted root position,
orientation and revolute joint angles before updating the robot model.
The same filtered pose and estimated velocities feed the SCH distance
queries and the pose feeds the MuJoCo display. The filter updates on
accepted inputs and holds the last estimate between packets. After a
tracking timeout, an invalid input or a new session, the next accepted
input seeds the filter with zero estimated velocity. The noise parameters
are configurable under `SSMPFL.HumanKalmanFilter` in the desktop profile.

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

```sh
smpl-nlf-live --panoramics-root "$PANORAMICS_ROOT"
```

Source ROS 2 and the superbuild install before running. Use
`--placement` for the camera calibration and `--config` for local path options.
The launcher uses `share/human_description` from its install prefix by default.
The NLF checkpoint supplies landmark definitions. This launch uses the stock
body proportions and skips surface reconstruction.

The tracking worker estimates the floating base and articulated joints from
the NLF positions and their uncertainties. The mc_rtc plugin applies the poses,
calculates velocity from source timestamps, and publishes tracking freshness.
The Kinova controller maps each SSM+PFL region to its hulls and uses the
closest SCH result. MuJoCo displays those same hulls.

## Physical Kinova

Use the same camera and placement configuration with the hardware flag.

```sh
smpl-nlf-live --hardware --panoramics-root "$PANORAMICS_ROOT" --placement /path/to/placement.json
```

The launcher uses the existing Kortex settings in
`~/.config/mc_rtc/mc_rtc.yaml` (or `mc_rtc.conf`) and starts mc_kortex at
1 kHz with startup posture motion disabled. The optional MuJoCo viewer
mirrors the measured Kinova and the filtered human from the hardware
controller. Use `--no-mujoco` or `--headless` to skip the viewer.

The shared desktop and hardware profile permits position control before human
acquisition. After acquisition the SSM+PFL rows use the last filtered pose for
up to `SSMPFL.MaxSampleAgeSeconds`. The shared profile sets
`SSMPFL.PauseOnTrackingLoss: false`, so the controller clears the expired
human rows and continues position control after the timeout. The viewer
retains the last pose. Valid tracking reactivates the rows automatically.
With this setting, expired human tracking provides no human separation
constraints.

## Replay recorded landmarks

In one terminal, start the desktop simulator with an external pose topic.

```sh
smpl-nlf-live --simulator-only --topic /nlf/replay/human_pose
```

In a second terminal, publish landmarks from the recording at their source cadence.

```sh
python -m smpl_nlf.landmark_fit \
  --recording "$RECORDING" \
  --urdf ../install/share/human_description/urdf/human.urdf \
  --placement smpl_nlf/config/kinova_camera_placement.example.json \
  --topic /nlf/replay/human_pose \
  --output /tmp/nlf-replay.jsonl
```

For an offline articulated fit, omit `--topic` and use an NPZ output path.
Existing dense recordings can supply their saved landmark observations.

- [Historical SMPL cache replay and camera placement](docs/REPLAY.md)
- [Camera latency benchmark](camera/BENCHMARK.md)
