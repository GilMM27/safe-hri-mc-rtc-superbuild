Current live session: `SMPL_LIVE_TIMEOUT_S=5 SMPL_LIVE_HOLD_FOR_CONTROL=1`.
See `CONTROL_HOLD.md` for the now-enabled frozen-human controller policy;
the initial guarded-mode measurements below describe the earlier run.

# Live Kinova SSM/PFL run

The visible isolated simulator is running `KinovaPositionSSMPFLDamperController`,
the SSM/PFL variant selected in the user's current configuration. The forced
`SMPL_STATIONARY_ROBOT` hold is absent. The existing live camera/fitter producer
continues independently; human physical contacts remain disabled.

Configuration: `/home/gilberto/workspace/safe-rl-qp-mc-rtc-superbuild/datasets/panoramics-smpl/live/mc_rtc-ssmpfl.yaml`. Controller widgets
connect to dedicated IPC endpoints `ssmpfl_gui_pub.ipc` and `ssmpfl_gui_rep.ipc`,
with loopback TCP ports 14242/14343. Shared user configuration and other session
processes were not changed. The controller module is linked read-only into a
task-owned module directory with its own copied configuration.

The bridge now estimates each capsule attachment body's world linear velocity
from consecutive source-time positions and angular velocity from the relative
world rotation. Witness velocity is body translation plus angular cross-offset.
These use actual source timestamp differences, not simulation tick spacing.
The first frame, explicit invalid observations, session changes and long gaps
leave velocities unavailable until a consecutive valid pair exists. The native
test verifies a known translation produces 0.05 m/s for all 98 monitored pairs.

The captured controller log contains 32345 samples:

- Maximum active region/link pairs: 98.
- Successful QP samples: 15744.
- QP-running samples: 15744.
- Robot joint position ranges (rad): [0.3625212, 1.509206, 0.33928800000000026, 1.2703646, 0.116723, 0.43501220000000007, 0.15412559999999997].
- Paused-input samples: {'distance snapshot unavailable or worker error': 16375, 'human velocity unavailable at head/joint_1': 226, '': 15744}.

The controller pauses on unavailable/stale live geometry or human velocity;
input checks were not relaxed. `ssmpfl-validation.json`, `ssmpfl-log-snapshot.csv`,
`ssmpfl-simulator.log` and `ssmpfl-logs/` contain runtime evidence. Four live
bridge tests passed, including invalid-frame velocity reset and known motion.
The complete native simulator build and diff formatting checks passed.

Run the same simulation (the camera/live fitter must already be running):

```sh
SMPLH_CACHE=/home/gilberto/workspace/safe-rl-qp-mc-rtc-superbuild/datasets/panoramics-smpl/live/cache \
SMPL_LIVE_PATH=/home/gilberto/workspace/safe-rl-qp-mc-rtc-superbuild/datasets/panoramics-smpl/live/latest.bin \
SMPL_LIVE_STATUS_PATH=/home/gilberto/workspace/safe-rl-qp-mc-rtc-superbuild/datasets/panoramics-smpl/live/simulator-status.json \
SMPL_LIVE_TIMEOUT_S=0.5 SMPLH_CONTACT_MODE=off SMPLH_ROBOT_GROUP=3 \
SMPLH_DISTANCE_MODE=sch_approx \
MC_MUJOCO_GUI_PUB_URI=ipc:///home/gilberto/workspace/safe-rl-qp-mc-rtc-superbuild/datasets/panoramics-smpl/live/ssmpfl_gui_pub.ipc \
MC_MUJOCO_GUI_REP_URI=ipc:///home/gilberto/workspace/safe-rl-qp-mc-rtc-superbuild/datasets/panoramics-smpl/live/ssmpfl_gui_rep.ipc \
  /home/gilberto/workspace/build/mc_mujoco/src/mc_mujoco --sync \
  -f /home/gilberto/workspace/safe-rl-qp-mc-rtc-superbuild/datasets/panoramics-smpl/live/mc_rtc-ssmpfl.yaml
```

Placement is still configured and uncalibrated. This is a simulation run, with
source-time finite-difference velocity estimates; it does not establish
hardware safety or physical body coverage.

Scene configuration: copy the normal `ground.yaml` into the dedicated mc_mujoco
configuration directory as well as `kinova.yaml`. In this setup, `ground.yaml`
selects `kinova_gen3/kinova_table.xml`, which supplies the table, checker floor,
lighting and skybox. Restored and visually verified in `ssmpfl-scene-restored.png`.


Live tracking gaps now retain the last valid human pose at full opacity,
including an invalid first packet after a producer restart. Only an accepted
valid pose advances the geometry revision. The mesh and capsules stay at that
pose while display-only distance queries continue against the robot's current
simulator state. The GUI labels this pose HELD and colors the held display amber.
Controller snapshots remain unavailable for stale/invalid motion; no held
observation is relabelled as fresh tracking. This removes geometry/display
popping without bypassing SSM/PFL's unavailable-input pause.
