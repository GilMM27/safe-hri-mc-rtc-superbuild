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

## Physical Kinova and Bota SensONE

The hardware profile uses `KinovaBota`, including the manufacturer's inertia for the bare BFT-SENS-ECAT-M8 and the `BotaForceSensor` at `bft_sens_ecat_m8_wrench`. Its +Z axis points out of the tool-side sensing flange. The controller aligns that axis with the direction into the CBSF plate. The flange centre is the impact point and the directional mass witness during approach and retraction. The remaining links use their closest convex witnesses to the registered measuring plate.

Enable the optional superbuild dependencies with:

```sh
cmake --preset relwithdebinfo -DWITH_Kinova=ON -DWITH_ROS_SUPPORT=ON -DWITH_Kinova_Bota=ON
cmake --build --preset relwithdebinfo --target mc_kinova kinova_position_SSM_PFL_controller
source /opt/ros/jazzy/setup.bash
source ../install/setup_mc_rtc.sh
source ../src/catkin_data_ws/install/setup.bash
```

The Bota driver's current URDF directory layout requires the accompanying changes in the `mc_robot_tools` dependency checkout. The controller checkout contains the Bota plugin and hardware trial implementation.

If `KinovaBota` fails to load ("No loadable robot with module KinovaBota"), mc_kinova was configured before mc_robot_tools was installed: it detects mc_robot_tools optionally at configure time and otherwise builds without the attached-tool variants. Reconfigure and rebuild mc_kinova so its configure log reports "mc_robot_tools found".

### Register the fixture and acquisition settings

Copy [bota.example.json](bota.example.json) and [hardware.example.yaml](hardware.example.yaml) to local configuration files outside the repository. The annotated example explains every field and gives conservative first-trial starting points; the launcher refuses to start while any required value is still null.

In the Bota driver config, set the serial number printed on the sensor and the dedicated EtherCAT network interface. EtherCAT uses raw frames on its own wired interface: do not share the interface used for the robot LAN or SSH, and do not route it over Wi-Fi. Use a compatible PoE injector and the manufacturer's [EtherCAT setup instructions](https://shop.botasys.com/blog/guides-tutorials-gen-0-3/getting-started-gen-0-ethercat-8). After every driver (re)build, re-run the driver's `scripts/set_ethercat_network_capabilities.sh` with sudo on that machine; it grants the built node binary `cap_net_raw`, so a rebuilt binary silently loses interface access until the script runs again. The experiment polls the driver synchronously at `output_rate` 1000 Hz with a sinc length of 51; the Gen 0 EtherCAT interface does not support the driver's asynchronous blocking-read mode at `output_rate` 0.

Measure the unloaded CBSF face centre and direction in the mc_rtc world frame, which is the Kinova base frame. A workable registration is:

1. Bolt the CBSF down and mark its measuring-surface centre. Measure the centre from the robot base with a ruler or calipers for a first `FixtureFace`, with `FixtureAxis` [0, 0, -1] for a horizontal plate facing up.
2. Refine it in the air: with the plate removed (or replaced by foam) and a large `Clearance`, start a trial and press Abort during PreImpact. Compare where the flange centre sits against the marked centre and correct `FixtureFace` by the observed offset. The Bota face is 63 mm across and the CBSF surface 80 mm, so the centre must be registered to a few millimetres.
3. Specify the actual measuring plate thickness, allowable travel, approach distances, contact/release/abort force thresholds, alignment tolerances and PFL velocity-model parameters.

Inspect the fixture, supporting structure, surrounding geometry, cable routing and robot reachability. The hardware SSM+PFL fixture model represents only the registered measuring plate, and independent protective measures are required for the physical experiment. Before launching, pose the arm by hand (for example through the Kinova web interface) so the sensor already sits near the pre-impact point, roughly above the plate and pointing at it: `mc_kortex` holds the startup posture as home, and PreImpact moves from there in one task-space motion.

### Check the sensor without running the robot

```sh
python3 experiments/cbsf/run_hardware.py --driver-config /path/to/bota.json --sensor-only
```

In a second terminal with the same ROS 2 environment, inspect the stream and tare the unloaded, stationary sensor if using the driver's tare rather than an mc_rtc calibration file:

```sh
ros2 topic hz /bft_sens_ecat_m8/bota_frame
ros2 topic echo /bft_sens_ecat_m8/wrench --once
ros2 service call /bft_sens_ecat_m8/tare std_srvs/srv/Trigger '{}'
```

This tare is the experiment's zero. No mc_rtc force-sensor calibration file is loaded for the Bota, so its default calibrator mass is zero and the controller's gravity-free wrench is the tared reading itself. The tool-side part of the bare sensor weighs 0.081 kg, so reorienting between the tare posture and the approach can still shift the reading by up to about 0.8 N, and cable strain can add more. Verify the sign of the force projected against the fixture approach axis by hand-loading the sensor toward the plate, record the unloaded baseline through the intended motion in a no-contact run, and check the measured sample rate. Set `ContactForceN` in the fixture config well above the observed baseline excursion. Keep the sensor on while using the following launcher command so the tare persists.

### Run a hardware trial

```sh
python3 experiments/cbsf/run_hardware.py --driver-config /path/to/bota.json \
  --fixture-config /path/to/hardware.yaml --existing-driver --dry-run
```

After verifying the profile, remove `--dry-run` to start mc_kortex. The launcher preserves the existing local Kortex connection settings, disables movement to an initialization posture, isolates the experiment controller and plugin configuration, and checks for valid advancing Bota samples before starting mc_kortex. The Start button requires 100 ms of valid unloaded data. Start remains manual on hardware. With `PauseBeforeApproach: true`, the settled trial enters `PreImpactHold` at the clearance point and does not descend until the GUI's Continue to Approach button is pressed; Abort in any state faults the trial and stops hardware controller updates. A force above the contact threshold during Approach immediately transitions to Retract. Release uses a lower threshold and five milliseconds of new unloaded samples. Invalid, overrange or stale readings, excessive force/travel, premature contact, alignment errors or a failed QP stop hardware controller updates. Use independent protective hardware and monitor the arm during commissioning.

The Bota sensor's native wrench and projected normal force (`Impact_bota_normal_N`) are logged with sample age, sensor timestamp, trial state, model effective mass, and observer estimate. Hardware `Impact_displacement` is the measured flange's geometric penetration relative to the registered unloaded face. Analyze a completed hardware trial with:

```sh
.venv/bin/python experiments/cbsf/analyze.py --hardware /tmp/mc-control-KinovaPositionSSMPFLController-latest.bin
```

The Bota reading is the live signal: it defines the online contact interval and triggers retraction. The CoboSafe CBSF is the ground truth. Export its force curve from CoboSafe-Vision as CSV and pass it to the analyzer, which aligns it to the Bota contact onset and scores the Bota and observer peaks, delays and RMSE against it:

```sh
.venv/bin/python experiments/cbsf/analyze.py --hardware \
  --cobosafe /path/to/cobosafe_trial.csv \
  /tmp/mc-control-KinovaPositionSSMPFLController-latest.bin
```

Repeat `--cobosafe` once per trial, in trial order. German exports (semicolons, decimal commas, `Zeit`/`Kraft` headers, milliseconds) are accepted. The CBSF-75 calibrated measuring range is 20 N to 500 N; the summary flags peaks outside it in `cobosafe_in_calibrated_range`. Retain the fixture calibration, trial ID and timestamps with the exported traces. Without `--cobosafe`, the analyzer falls back to the Bota trace as the reference for the observer comparison.
