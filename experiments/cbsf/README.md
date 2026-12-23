# Kinova Gen3 impact experiment

This simulation uses a single compliant plate as the right-hand SMPL-H region. It requires no AMASS data or tracking. The fixture is a research approximation. Only the 75 N/mm spring constant comes from the [CBSF-75 specification](https://www.gte.de/media/2024/06/cobosafe-cbsf_flyer_en.pdf). Plate mass (0.2 kg), damping (40 N·s/m), dimensions, travel and pose are example values. The yellow housing and teal plate sit on a 250 mm raised tabletop, with the unloaded plate face at z = 312 mm. The robot approaches vertically downward. The housing is visual only.

## Run

Build the modified sibling checkouts into the same prefix. Install mc_mujoco first, then mc_external_forces_observer and kinova_position_SSM_PFL_controller with WITH_SMPLH_CONTACT_LOGGING enabled. Rebuild consumers of SmplhContactForces.h because its snapshot layout changed. The observer needs the EF_Estimator::externalTorques callback even with feedback disabled. These changes are local to the dependency checkouts.

From the superbuild root run

~~~bash
source ../install/setup_mc_rtc.sh
experiments/cbsf/run.sh --sync
~~~

The launcher isolates the mc_rtc configuration via HOME and XDG_CONFIG_HOME for this process. Use the SensorImpact panel in mc_rtc_gui. Start runs one approach. First solved contact immediately triggers retraction. Complete requires return to within 0.01 rad of the initial joints and a settled approach velocity for 100 ms. Reset enables another trial. Abort, premature contact or contact following at least 5 ms of separation, exceeded travel, timeout, lost measurements during motion and QP failure latch Fault and stop command updates. Restart the simulation after a fault. A held command may continue to load the plate.

For an automatic trial without a viewer use

~~~bash
CBSF_AUTO_START=1 experiments/cbsf/run.sh --without-visualization --without-mc-rtc-gui --sync
~~~

Stop with Ctrl+C after the trial (about 9 simulated seconds for the default). Use the timestamped log path printed on startup for permanent comparisons.

~~~bash
.venv/bin/python experiments/cbsf/analyze.py /tmp/mc-control-KinovaPositionSSMPFLController-latest.bin
.venv/bin/python tests/test_cbsf_fixture.py
~~~

The analyzer needs mc_bin_utils, NumPy and Matplotlib. Pass several timestamped binary logs to compare speeds. Results under runs/cbsf include raw samples, aligned plots, a peak comparison and summary.csv. Peak delay uses the observer maximum through 100 ms after release. Impulse and RMSE use contact samples only. The spring-only prediction uses the last pre-contact normal speed and directional effective mass within the PFL margin. Multiple simultaneous contact points or separate impacts invalidate the pointwise comparison. Contact gaps shorter than 5 ms during rebound are treated as part of the same impact, counted in the summary, and excluded from the contact-only integral and RMSE.

## Adjust the trial

Edit [controller settings](.config/mc_rtc/controllers/KinovaPositionSSMPFLController.yaml) before launching. In the SensorImpact panel, edit the distances and position tolerance while in Rest. Reset after Complete to edit them for another trial. GUI changes last for the session. Save defaults in YAML.

- `Clearance` sets the pre-impact point above the unloaded face (0.14 m).
- `TargetPenetration` sets the nominal target depth below the face (0.055 m). The controller switches the target in one tick after settling for 100 ms. First contact triggers retraction. Actual plate travel is logged separately as `Impact_displacement`.

- `PositionTolerance` sets the Cartesian arrival tolerance in metres (0.002 m) for pre-impact, retraction and return to rest. The pre-impact and return settling conditions still require 100 ms.

The posture task pulls toward the resting configuration. A high posture weight can leave the point outside the configured position tolerance and trigger a timeout after 10 s. Position damping follows 2√Kₚ.

Remove the old `Speed` and `Overrun` keys from custom profiles. The position task gains and QP determine motion. `Impact_binding` indicates the selected link’s SSM+PFL row is within 0.000001 m/s of equality at the QP solution. Compare measured `Impact_velocity` against `Impact_limit` separately.

 Point is body-local. Change Body, Link and Point together for a different link. The point task leaves orientation free. Inspect clearance and reachability after any change.

In [fixture.xml](fixture.xml), the outer position is the unloaded face centre in world metres. The quaternion uses w x y z order and rotates local +Z into the approach direction. The red guide shows the approach axis. The table is attached to the fixture body and moves with the fixture pose. Sensor and table are in visual group 1. Keep the cbsf_ geom suffix, Region and sole constraint region consistent. Use one simulation step per controller tick. The seven safety rows monitor all links while the three force channels track the configured link.

## Hardware boundary

The controller depends on a MuJoCo fixture snapshot. Keep the launcher simulation-only. For later comparison, retain trial ID, fixture pose, contact region and link, sensor calibration and damping setup, timestamps and normal force in N. Align external traces to contact onset and compare only measurements in the calibrated range. Hardware acquisition, fixture registration and independent protective controls remain separate work. The example thresholds and measured peaks establish no hardware safety guarantee.
