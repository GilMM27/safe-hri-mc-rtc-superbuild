# Insta360 resolution and bitrate latency benchmark — 2026-11-27

Six isolated 10-second captures used the same ONE X2, four-thread projector,
GStreamer shared-memory transport, and Python `GstShmReader`. Each variant
changed the CameraSDK resolution/bitrate and the matching dual-fisheye projection
and transport dimensions. The embedded clock marker measured from arrival of an
encoded camera packet at the host streamer to return of its projected frame to
Python. It excludes camera exposure and encoding before packet arrival, preview
rendering, NLF inference, SMPL fitting, and the simulator.

| Camera stream | Bitrate | Reader fps | Packet arrival to reader, median / p95 |
| --- | ---: | ---: | ---: |
| 3840×1920 | 20 Mb/s | 21.0 | 101 / 151 ms |
| 3840×1920 | 10 Mb/s | 23.4 | 101 / 146 ms |
| 3840×1920 | 5 Mb/s | 24.4 | 99 / 139 ms |
| 2560×1280 | 20 Mb/s | 29.8 | 36 / 74 ms |
| 2560×1280 | 10 Mb/s | 29.9 | 32 / 57 ms |
| 1920×960 | 10 Mb/s | 30.0 | 24 / 35 ms |

Reducing bitrate at 3840×1920 gave little latency benefit. Reducing resolution
to 2560×1280 restored roughly 30 fps and cut measured host delay by about 70 ms.
1920×960 was faster still, with a larger loss of image detail. The test did not
assess projection calibration, NLF detection/fitting accuracy, or visual quality.
The default `smpl_nlf.run` path now uses 2560×1280 at 10 Mb/s, as requested.
Image quality and full NLF tracking at this resolution remain to be checked on screen.

The SDK and GStreamer reader sometimes failed to reconnect when profiles were
run back-to-back. Each successful result above was collected in a separate
camera process invocation after the previous one had exited. Reproduce with:

```sh
python -m smpl_nlf.camera.benchmark \
  --panoramics-root "$PANORAMICS_ROOT" --insta360-sdk-root "$INSTA360_SDK_ROOT" \
  --output /tmp/smpl-camera-benchmark --duration 10 --profiles 2560-10
```

Each profile writes its exact generated source, camera log, and JSON result to
its output directory. `PANORAMICS_LATENCY_PROBE=1` writes a diagnostic clock
marker into the first eight BGR pixels and is enabled only by this benchmark.
