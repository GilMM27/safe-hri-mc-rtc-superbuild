"""Validate CBSF hardware launcher configuration guards."""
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
