# Normal workspace

The integration lives in the normal checkouts, with no temporary source, binary,
Python environment, or dataset dependency. Unix sockets remain under `/tmp`
because their pathname length is limited.

Start the camera, dense live fitter and headful Kinova SSM/PFL damper simulator:

```sh
cd /home/gilberto/workspace/safe-rl-qp-mc-rtc-superbuild
/home/gilberto/.venvs/panoramics-smpl-live/bin/python -m smpl_nlf.run
```

Hold a T-pose for initialization. Ctrl-C stops all three processes.
`--simulator-only` uses an existing producer; `--dry-run` prints the commands.
`--headless` disables both viewers. The default retains the table and background,
uses a five-second timeout, and enables `SMPL_LIVE_HOLD_FOR_CONTROL=1`: after an
accepted pose, tracking gaps freeze human geometry and model its velocity as zero.
Placement remains configured and uncalibrated. Human physical contacts are off.

Persistent assets, recording, status, and logs: `datasets/panoramics-smpl/`.
Runtime profile: `datasets/panoramics-smpl/live/mc_rtc-ssmpfl.yaml`.
The installed simulator is `/home/gilberto/workspace/install/bin/mc_mujoco`.
The normal mc_mujoco user configuration now uses identity human placement;
its ground/table configuration is preserved.

Rebuild the existing normal component build directories with `cmake --build`
and `cmake --install`, in order: `mc_rtc`, `kinova_position_SSM_PFL_controller`,
`mc_mujoco`, and `ssmpfl-position`, under `/home/gilberto/workspace/build/`.
The last directory builds the selected damper prototype.
For subsequent superbuild configuration use `cmake --preset panoramics-live`
and `cmake --build --preset panoramics-live`; this selects the local integration
branches instead of checking out the remote PR tips over them.

Local integration branches are above these open PR stack tips:

| Repository | PR chain | Normal checkout branch |
| --- | --- | --- |
| superbuild | #43 → #42 | feat/panoramics-capsule-offline |
| mc_mujoco | #2 → #3 | feat/panoramics-capsule-offline |
| controller | #2 → #3 → #4 | feat/panoramics-live-integration |
| mc_rtc | #1 → #2 | feat/ssm-pfl-position-constraint |

PANORAMICS remains on `feature/so3-init`; distance API remains on `main`.
Neither has an open PR. Existing PANORAMICS edits and the secondary controller
clone are preserved. No integration commits were pushed.

Pre-migration patches, untracked archives, Git references, configuration backup,
and verification logs are in
`/home/gilberto/workspace/migration-backups/smpl-live-20261127/`.
The mc_rtc work was already identical to PR #2, and is additionally retained in a stash.

Validation: all normal builds/installations passed; three CTest controller/prototype
checks, eleven Python/native checks, and the explicit held-control native test passed.
The installed simulator ran with the persistent profile and reported
`snapshot_ready`, `geometry_ready`, and `controller_using_held_pose` true.
Processes were stopped after validation.
