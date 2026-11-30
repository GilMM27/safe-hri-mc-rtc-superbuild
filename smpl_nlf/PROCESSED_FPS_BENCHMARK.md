# Live processed FPS measurements

Measured on 2026-11-27 with the connected Insta360 ONE X2, 2560×1280 ERP at
10 Mb/s, RTX 5050 Laptop GPU, NLF-S, and the same resumed SO(3) orientation.
Each short run processed up to 90 frames. FPS uses the first and last recorded
camera-source timestamps; stage numbers are median per-frame wall times.

| Live configuration | Processed FPS | Tangent median | Projection | NLF-S |
| --- | ---: | ---: | ---: | ---: |
| Headless, old two-pass projection | 13.1 | 1600 px | 20.9 ms | 17.2 ms |
| Headless, fused projection | 21.2 | 1600 px | 6.8 ms | 21.1 ms |
| Fused projection, full-size overlay, viewer | 9.5 | 1600 px | 8.7 ms | 20.9 ms |
| Fused projection, compact overlay, viewer | 21.1 | 432 px | 4.1 ms | 19.7 ms |

The compact-overlay viewer run had a different tangent size, so its FPS cannot
isolate the overlay improvement. A fixed-1600-pixel run reduced median viewer
result interval from 92 ms to 37 ms, but target recovery lowered its overall
rate; this is a per-frame comparison only.

With the simulator's 3D window also running, one 90-frame run had a median
tracking display interval of 109 ms and NLF-S inference of 53 ms. Two YOLO
recovery events added roughly 17 seconds, reducing whole-run FPS to 3.4. In a
short run with simulator visualization disabled, the first 11 frames averaged
19.9 FPS before recovery began. That run ended during a failed recovery, so it
does not establish sustained headless-simulator throughput. The fused recovery
adapter was subsequently corrected to rectify frames for resumed YOLO recovery;
the correction has an integration test but has not yet been measured through a
successful live recovery.

The full-system result depends strongly on scene, target lock, and simulator
load. The simulator GUI uses the Intel graphics device on this machine, while
NLF-S uses the RTX GPU; the slowdown is therefore not direct competition for
one GPU. Use `--simulator-headless` to retain the Panoramics viewer while
disabling the simulator 3D window and mc_rtc GUI. The short headless run is
directional evidence only, since a sustained target-locked comparison remains
unavailable.

To isolate fitting contention when the camera scene no longer contained a
stable person, 60 dense NLF-S calls on a saved real camera frame were paired
with real SMPL fits on a separate worker while the original simulator GUI ran.
NLF-S median inference was 34.4 ms with GPU fitting and 26.2 ms with CPU
fitting. Both completed 49 fits and replaced 11 queued observations. On ten
saved tracking frames, CPU and GPU fits differed by at most 0.000104 in a qpos
component, 0.0000165 m in a vertex component, and 0.000000081 m in residual.
The live fitter therefore defaults to CPU; this contention benchmark is not a
substitute for a sustained camera test with a visible person.

A separate 120-frame dense NLF-S workload ran with the original simulator GUI
and wrote the same per-frame predictions to NPZ. Synchronous recording reached
34.8 FPS; the bounded background writer reached 44.5 FPS including the final
drain, with all 120 frame files present. This is an offline throughput check,
not a live tracked-person FPS measurement.

In another static dense NLF-S comparison, an independent camera preview reader
and the Panoramics viewer changed median inference time from 14.4 ms to 16.1 ms
(69.4 to 58.4 inference calls per second). Preview transport accounts for
roughly 1–2 ms in this setup, so the remaining large live delays are more
likely to come from target recovery and full-system load. The latest camera
frame contained no full-body target, preventing a sustained tracking run after
the CPU fitter and background output writer changes.
