# SSM+PFL implementation evaluation

## Result

Keep the fixed QP rows and the explicit SSM+PFL budget. An optimized
`SSMPFLFunction` is installed in the superbuild. In an O2-matched 98-pair
update benchmark, its median time was 245 µs versus 283 µs for the previous
installed version, a 13% reduction. Rows and bounds matched numerically.

The damper-style prototype remains in `/tmp/ssmpfl-damper-eval`; it was not
installed. Its matched-build result showed no hard-mode gain and a soft-mode
regression, while adding a custom distance function, task dynamic, and slack
variable. TVM itself was not changed.

## Why the damper prototype did not replace the rows

TVM's stock second-order `VelocityDamper` expects a position-level function.
The current SSM+PFL function uses joint acceleration as its variable, so the
stock damper cannot wrap it directly. The prototype supplied measured
distance, relative velocity, a negative approach Jacobian, and Jacobian
drift through a new position-level function. A custom task dynamic applied
the existing SSM+PFL speed budget; weighted soft rows needed a position-level
slack variable whose second derivative represented QP slack.

The prototype still called the existing budget calculator and copied its row
data. It established that this TVM formulation can match an active hard QP
solution and weighted soft slack; it did not remove the budget calculation.
Earlier timings that showed a large damper slowdown were invalid because
the prototype had been built without optimization while the baseline was
optimized.

With both built at O2, twelve CPU-pinned, 30-tick trials per mode gave:

| Mode | Previous rows | Damper prototype |
| --- | ---: | ---: |
| Hard, update and solve | 322 µs/tick | 321 µs/tick |
| Weighted soft, update and solve | 2152 µs/tick | 2297 µs/tick |

These figures apply to the baseline-derived prototype, not every possible
independent damper implementation.

## Direct-row optimization

The optimized function indexes configured region/link pairs once, reuses
RBDyn Jacobian objects by robot body, and reuses full Jacobian and scratch
matrix storage. It still builds the next complete batch separately and
swaps it into the active rows only after validation succeeds. Its speed
formula, fixed row count, `0 ≤ 0` clear behavior, and public API are unchanged.

Twelve alternating, CPU-pinned trials used the same 98-pair Kinova workload
and matched O2 compiler optimization. Each trial timed 1000 row updates:

| Library | Median update time |
| --- | ---: |
| Previous installed mc_rtc | 283 µs |
| Optimized mc_rtc | 245 µs |

An independent calculator in the temporary benchmark produced identical
rows and bounds. Its roughly 215 µs update time excludes some production
validation, diagnostics, and row-data work, so it is not the claimed
production result. Raw timing data is in
`/tmp/ssmpfl-damper-eval/optimized-scratch-o2-rerun.json`.

The focused mc_rtc test passes with changing witness points, late invalid
measurements, and recovery. The observer-enabled Kinova smoke test passes
against the optimized build and again against the installed libraries. The
matching installed headers and libraries were backed up to
`/tmp/ssmpfl-optimized-backup-20261125-181157`.

## Independent position-level prototype (2026-11-26)

`prototypes/ssmpfl_position` contains a standalone position-level TVM
implementation. It computes its own Jacobians, inertia, directional PFL
allowance, SSM allowance, and moving-human pointwise budget; it does not copy
the installed constraint's rows. Its distance function reports metres and
local derivatives; a custom order-two task dynamic applies the speed rule.
Soft relaxation is a virtual acceleration scaled by `dt` into m/s. TVM and
the running controller were not changed.

In a 98-pair active-row case, separate solvers produced acceleration
differences of `2.19e-14` (hard) and `5.30e-10` (soft); soft slack matched
within `1e-3 m/s`. Tests cover reordered snapshots, changed witness and
normal, both sides of the distance margin, moving-human zero floor, invalid
batches, inactive clearing, recovery, and changed effective mass at constant
measured distance. These establish equivalence for the sampled cases.
Both registered prototype tests passed, and the existing Kinova controller
smoke executable exited successfully against the unchanged installed build.

One pinned RelWithDebInfo run on CPU 0, after ten warmup ticks, measured the
following median and p95 over thirty ticks per mode. Both implementations
used the same 98-pair snapshot sequence and alternated execution order.

| Mode and implementation | Update median / p95 (µs) | Solver call median / p95 (µs) |
| --- | ---: | ---: |
| Hard, fixed rows | 162.7 / 165.3 | 5.2 / 6.4 |
| Hard, position level | 153.6 / 155.9 | 5.1 / 7.1 |
| Soft, fixed rows | 170.2 / 192.3 | 410.6 / 1466.3 |
| Soft, position level | 160.2 / 171.3 | 395.1 / 1421.7 |

The solver call includes TVM assembly and QP solve; the public mc_rtc timing
hook does not separate them. A second run had different p95 values, so these
small timing differences are not a demonstrated performance gain. The solver
is fast in the repeated hard case after its first active solve, which limits
comparison with the earlier cold active-row benchmark. Keep the installed
fixed-row constraint for now. A replacement decision needs broader geometry
and controller-level tests, and separate profiling if performance matters.
This prototype does not address near-contact tangential speed or establish a
physical PFL guarantee.

## mc_rtc integration validation

The fork's `SSMPFLConstraint` now uses a position-level distance function and
custom order-two budget dynamics, while retaining its configured pairs,
controller-facing methods, logs, arrows, and fixed task lifecycle. The old
installed fixed-row build remains available as the comparison baseline; the
integrated build has not been installed. The `SSMPFLConstraint` C++ layout
changed, so matching headers and libraries must be deployed together and
controllers that include its header must be rebuilt. Its tests cover a changed human speed
budget across solves, invalid and overflowing measurements, clearing, hard
solves at 1, 5, and 20 ms, and soft solves at the same timesteps with two
penalty weights. Additional fixed-base cases change robot pose, witness, normal,
and human velocity across solves, and verify fixed-body zero mobility and a
small positive directional mobility.
The actual superbuild `mc_solver` target builds with the synchronized source.
The original Kinova controller smoke test passes when built
against the integrated headers and loaded with the isolated solver library.

For five alternating CPU-pinned runs of 1,000 98-pair updates each, the median
per-update time was 206.9 µs for the installed fixed-row constraint and
206.2 µs for the integrated position constraint. Each executable was built
with RelWithDebInfo, and library selection was checked with `ldd`. The
independent row calculator matched the integrated raw rows exactly and the
bounds within 2.1e-16. These short update-only measurements do not establish a
performance improvement or measure end-to-end controller timing.

A 12-second wall-clock headless MuJoCo run used the drink cache and the
original Kinova controller linked to the isolated integrated solver. Its
controller log contains 3,413 samples: 3,407 reported all 98 pairs active
and solver success, and the first six reported the initial unavailable
snapshot fallback. The closest reported separation ranged from 0.192 to
0.268 m; the tool target was held and the run did not exercise contact. The
run was stopped by its time limit. This checks live snapshot flow and QP
operation for one playback; it does not measure contact force or establish
behavior for all human motions.

A further 45-second wall-clock playback covered 44.3 seconds of simulation.
After 14 startup fallback samples, all 44,291 remaining samples reported 98
active pairs and a successful QP solve. The closest reported separation was
0.153 m, so this exercises sustained snapshot updates without contact.
