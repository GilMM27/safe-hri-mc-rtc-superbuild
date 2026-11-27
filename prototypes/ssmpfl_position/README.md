> The production integration now lives in the local `mc_rtc` fork as
> `mc_solver::SSMPFLConstraint`. This directory preserves the earlier standalone
> experiment and its separately named controller for comparison; it is not the
> source of the integrated constraint. See the evaluation report for validation.

# Position-level SSM+PFL prototype

This standalone target evaluates a position-level SSM+PFL constraint against
the installed fixed-row `mc_solver::SSMPFLConstraint`. It also builds the separately named `KinovaPositionSSMPFLDamperController`
from the controller snapshot in `controller/`. This controller replaces its
configured SSM+PFL constraint with `PositionConstraint`, which uses the new
distance function and budget dynamics. Pair-arrow GUI controls are available.

`DistanceFunction` takes a complete MuJoCo-style measurement batch and
independently computes the sampled gap, robot-point Jacobian, Jacobian drift,
directional inverse mass, and regional SSM+PFL speed budget. It exposes gap
in metres and its local TVM derivatives. `BudgetDynamics` asks for a next-step
gap rate that preserves the pointwise robot speed rule, including the
moving-human zero floor. The budget has an explicit TVM output dependency.
The sampled witness, normal, and human velocity are frozen for the QP step;
this is a local surrogate rather than a globally differentiable distance
function. In soft mode a virtual position variable contributes an acceleration
whose product with `dt` is the reported relaxation in m/s.

Build and run with the superbuild installation available:

```sh
cmake -S prototypes/ssmpfl_position -B /tmp/ssmpfl-position-build \
  -DCMAKE_PREFIX_PATH="$HOME/workspace/install" -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build /tmp/ssmpfl-position-build -j2
source "$HOME/workspace/install/setup_mc_rtc.sh"
ctest --test-dir /tmp/ssmpfl-position-build --output-on-failure
taskset -c 0 /tmp/ssmpfl-position-build/ssmpfl_position_prototype bench
taskset -c 0 /tmp/ssmpfl-position-build/ssmpfl_position_prototype bench soft
```

The prototype builds its candidate from the integrated mc_rtc source tree.
Set `SSMPFL_MC_RTC_SOURCE_DIR` at CMake configure time if that checkout is not
at `../src/mc_rtc` relative to the superbuild root.

The test compares independently computed rows and active QP solutions in
separate solvers. It checks a shuffled 98-pair batch, changed contact point,
normal, margin crossing, human approach and recede, hard and soft solves,
positive soft slack, rejected invalid batches, clear, recovery, fixed task
count, and a budget change at constant measured distance.

The benchmark alternates baseline/candidate execution order, warms up for ten
ticks, then reports median and p95 over thirty 98-pair ticks. `run` is the
public mc_rtc solver call, so it includes TVM assembly and solve; the public
solver timing API does not split them. These are exploratory timings, not
evidence of a speed improvement. The near-contact full point-speed behavior
documented in `doc/ssm-pfl.md` is outside this architecture prototype.

The separate controller smoke test checks valid replacement, stale and invalid
input clearing with QP skip, reset, and recovery against the prototype adapter.
All three registered tests pass. The GUI launch used
`/tmp/ssmpfl-position-build/mc_rtc_damper.yaml`, with module path
`/tmp/ssmpfl-position-build/controller/src` and the `drink` cache.
The startup message `SSM+PFL POSITION DAMPER prototype active: 98 pairs`
identifies the implementation.
