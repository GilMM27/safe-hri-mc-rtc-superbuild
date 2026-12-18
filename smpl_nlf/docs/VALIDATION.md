# SMPL/NLF validation

## Run the checks

With the Python environment from the [live setup guide](../README.md) active,
run the package tests from the superbuild checkout.

```sh
python -m unittest discover -s smpl_nlf/tests -t . -v
python -m unittest discover -s tests -p 'test_smplh*.py' -v
```

The native probes check cache playback and ROS packet reception, pose revision and
distance consistency, invalid input, session restart, expiry, and held-pose
behavior. See the [native replay build and fixture instructions](REPLAY.md#native-replay-checks).

## Recorded replay

A 96-observation Insta360 ONE X2 capture on 2026-11-26 contained 95 valid
predictions over 11.5 seconds. Fixed-shape fitting preserved source receive
timestamps and the missing observation. Across the 95 valid frames, the
maximum skeleton discrepancy was 0.38 µm and the maximum capsule endpoint
discrepancy was 0.39 µm against MuJoCo. Native replay checked 9,408
region/link pairs, suppressed the snapshot at the missing frame, and reset
to the first observation.

| Metric | Median | p95 |
| --- | ---: | ---: |
| NLF inference | 20.75 ms | 39.09 ms |
| Fixed-shape frame fit | 17.29 ms | 21.49 ms |
| Weighted fit residual | 15.71 mm | 25.40 mm |

A separate stationary replay used the legacy Kinova hold controller.
All seven joints stayed fixed with `SMPL_STATIONARY_ROBOT=1`.
Exact FCL capsule and mesh measurements differed across the matched
pairs. This offline comparison used identical robot geometry and poses.

## Live streaming and held-pose control

One camera-to-simulator run published 473 packets, including 408 valid fits.
Source-receive to pose-publication age was 285 ms median and 349 ms p95.
All 75 available distance snapshots sampled in a 30-second audit matched
the displayed pose revision.

A separate live run used the standalone SSM+PFL damper controller that
preceded the integrated `mc_rtc` implementation. During a 6.25-second
producer pause with held-pose control enabled, the geometry revision
stayed fixed while distances were recomputed against the robot. The final
600 logged ticks all solved successfully with 98 active pairs. These were
simulation runs with physical human contacts disabled and approximate
camera placement.

## Processing throughput

Short captures on 2026-11-27 used 2560×1280 ERP at 10 Mb/s, NLF-S, and an
RTX 5050 Laptop GPU. At a fixed 1600-pixel tangent size, fused projection
reduced median projection time from 20.9 to 6.8 ms and increased processed
headless throughput from 13.1 to 21.2 FPS. Runs with both viewers were strongly
affected by target recovery and simulator load. See the separate
[camera transport benchmark](../camera/BENCHMARK.md) for host-side latency
measurements across camera profiles.

## Integrated SSM+PFL constraint

The position-level constraint passed the four focused mc_rtc test cases,
including 1, 5, and 20 ms timesteps, hard and soft bounds, moving witnesses,
zero directional mobility, invalid snapshots, and clearing. The production
Kinova position controller passed its smoke test against the rebuilt library.

In an earlier matched build with 98 pairs, the direct acceleration rows and
the position-level constraint took 206.9 µs and 206.2 µs median per update,
respectively. The raw rows matched exactly and the bounds differed by at most
2.1e-16. The benchmark measured row updates only.

A headless MuJoCo playback covered 44.3 seconds of simulation. After 14
startup fallback samples, all 44,291 remaining samples had 98 active pairs
and a successful solve. The minimum reported separation was 0.153 m.
