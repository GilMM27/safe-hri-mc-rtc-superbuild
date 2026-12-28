"""Validate CBSF hardware launcher configuration guards."""
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
LAUNCHER = ROOT / "experiments/cbsf/run_hardware.py"


def driver_config(serial):
    return {"driver_config": {
        "product_name": "BFT-SENS-ECAT-M8",
        "serial_number": serial,
        "communication_interface_name": "CANopen_over_EtherCAT_gen0",
        "communication_interface_params": {"network_interface": "eth-test"},
        "sensor_operation_params": {"sinc_length": 51},
        "driver_operation_params": {"transform_imu_to_wrench_frame": False}}}


def load_launcher():
    spec = importlib.util.spec_from_file_location("cbsf_run_hardware", LAUNCHER)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def fixture_config(pause):
    trial = {
        "FixtureFace": [0.3, 0.0, 0.31], "FixtureAxis": [0.0, 0.0, -1.0],
        "FixtureRadius": 0.04, "FixtureThickness": 0.01, "Clearance": 0.1,
        "TargetPenetration": 0.002, "MaxTravel": 0.004,
        "PositionTolerance": 0.002, "OrientationToleranceRad": 0.05,
        "LateralToleranceM": 0.005, "ContactForceN": 10.0,
        "ReleaseForceN": 5.0, "MaxForceN": 150.0, "PauseBeforeApproach": pause}
    return {"SensorImpact": trial, "ForceMaxN": 70.0,
            "JointVelocityPercent": 0.25, "StoppingTimeSeconds": 0.5,
            "DistanceMarginM": 0.05}


class FixtureConfigTest(unittest.TestCase):
    def profile(self, pause):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "hardware.yaml"
            path.write_text(json.dumps(fixture_config(pause)))
            return load_launcher().controller_profile(path)

    def test_pause_before_approach_is_preserved(self):
        profile = self.profile(True)
        self.assertIs(profile["SensorImpact"]["PauseBeforeApproach"], True)

    def test_pause_before_approach_must_be_boolean(self):
        with self.assertRaises(ValueError):
            self.profile("yes")


class DriverConfigTest(unittest.TestCase):
    def dry_run(self, config):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "bota.json"
            path.write_text(json.dumps(config))
            return subprocess.run(
                [sys.executable, str(LAUNCHER), "--driver-config", str(path),
                 "--sensor-only", "--dry-run"],
                capture_output=True, text=True)

    def test_empty_serial_is_rejected(self):
        result = self.dry_run(driver_config(""))
        self.assertNotEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_filled_serial_is_accepted(self):
        result = self.dry_run(driver_config("SN000001"))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("bota_driver_node", result.stdout)
        # Gen 0 EtherCAT is a polling interface; asynchronous output is unsupported.
        self.assertIn("output_rate:=1000.0", result.stdout)


if __name__ == "__main__":
    unittest.main()
