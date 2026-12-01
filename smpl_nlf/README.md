# Live SMPL/NLF playback

The live pipeline fits dense NLF observations to a fixed-shape SMPL model and
streams fitted poses to MuJoCo for Kinova SSM+PFL playback.

## Build and launch

Use a Linux superbuild with ROS 2 and Kinova support. Follow the
[root README](../README.md) for system dependencies. Supply an unpacked
Insta360 CameraSDK and a compatible private PANORAMICS checkout, including
its submodules, model assets, SO(3) live-viewer changes, and
`camera/insta360/streamer.cpp`. The live preset pins the dependency commits that contain the integration.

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
with the regular workspace. If you override `CMAKE_INSTALL_PREFIX`, source the setup script from that prefix. Follow the private PANORAMICS
setup for its live Python and GStreamer dependencies in the same environment,
and use a PyTorch build that supports the target CUDA device. The SDK remains
an external dependency. The streamer uses the SDK location configured at build
time, and needs OpenCV, FFmpeg, and the GStreamer tools and shared-memory plugin.
For Python development, install the package in the active environment with
`python -m pip install -e .`.

## Launcher configuration

Save your reusable paths in `~/.config/smpl-nlf/live.yaml` (or
`$XDG_CONFIG_HOME/smpl-nlf/live.yaml`).

```yaml
panoramics_root: ~/work/PANORAMICS_PRIVATE
fit: ~/work/superbuild/datasets/panoramics-smpl/validation/camera-fit
cache: ~/work/superbuild/datasets/panoramics-smpl/live/cache
# producer_python: ~/.venvs/panoramics-smpl-live/bin/python
# placement: ~/calibration/kinova-camera.json
# run_root: ~/work/smpl-nlf-runs
```

Use your existing fixed-shape fit and matching playback cache. Relative paths
in YAML are relative to the config file. You can also set `smpl_checkpoint`
and `camera_config` there. Command-line paths override YAML, and `--config FILE`
selects another YAML file. Set `producer_python` to use a dedicated
PANORAMICS interpreter while keeping the launcher in your current shell.

With the superbuild environment and Python venv active, launch from any
directory.

```sh
smpl-nlf-live
```

The launcher creates a new timestamped directory below `run_root`. By default
it uses `$XDG_STATE_HOME/smpl-nlf/runs` or `~/.local/state/smpl-nlf/runs`.
Use `--run-dir` to choose a specific new directory. The launcher stages a copy
of the cache. The shipped placement is an approximate tabletop example.

Use `--dry-run` to print the commands without creating a run directory,
`--headless` to omit both viewers, or `--max-frames 300` for a bounded run.
For an external producer use `--simulator-only --packet "$PACKET"` and supply
its matching cache in YAML or via `--cache`. That cache must have the producer's
`live_identity.txt`.

## Simulator and controller behavior

The live profile enables the installed `KinovaPositionSSMPFLController` with
the position-damper `ssmPfl` constraint and selects mesh separation explicitly.
It uses the installed Kinova scene, a 10 ms control period, and disables physical human contacts. The camera build defaults to 2560×1280 at 10 Mb/s.

The live mesh distance worker uses SCH with up to 256 faces per convex patch.
Larger patches can bridge more surface concavities. Set
`SMPLH_SCH_PATCH_FACES=64` for the finer approximation used by earlier live runs.
The controller still applies the configured sample-age and robot-witness checks.

The launcher sets `SMPL_LIVE_TIMEOUT_S=0.5` and
`SMPL_LIVE_HOLD_FOR_CONTROL=0`. Invalid or expired input pauses control while
retaining the last pose for display. Fresh valid input is needed to resume.
The timeout is a provisional simulation default: the recorded source-to-publish
p95 was 349 ms, and slower hosts can pause frequently. It does not account for
camera exposure and encoding latency. Measure end-to-end latency and establish
appropriate limits for each deployment.

Fits with a weighted vertex RMS residual above 0.08 m are published as invalid.
This threshold is a provisional quality screen informed by the recorded replay,
not a validated bound on human position or a guarantee of detection. Calibrate
and validate the threshold, camera placement, tracking coverage and stop behavior
for the intended conditions. This simulation pipeline is not certified for
hardware safety. The launcher and direct producer can set `--live-max-fit-residual-m` to
a finite positive value appropriate to their validation.

The producer keeps the latest queued observation and publishes each fitted
pose with an atomic file rename. Each packet carries session and sequence IDs,
a source receive timestamp, validity, cache identity, 99 qpos values, and
6,890 posed vertices. The simulator polls without blocking and checks packet
identity, ordering, and freshness. Use the per-run producer and simulator
status logs to inspect dropped observations, accepted pose revisions, and
snapshot readiness.

## Further workflows

- [Record a sequence, build a cache, calibrate placement, or run native replay checks](docs/REPLAY.md)
- [Validation results and test commands](docs/VALIDATION.md)
- [Camera latency benchmark and reproduction command](camera/BENCHMARK.md)
