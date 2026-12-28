"""Parse and align synthetic CoboSafe-Vision CSV exports."""
import importlib.util
from pathlib import Path
import tempfile
import unittest

try:
    import numpy as np
except ImportError:
    np = None

ROOT = Path(__file__).resolve().parents[1]


def load_analyze():
    spec = importlib.util.spec_from_file_location(
        "cbsf_analyze", ROOT / "experiments/cbsf/analyze.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@unittest.skipIf(np is None, "requires NumPy")
class CobosafeParseTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            cls.analyze = load_analyze()
        except ImportError as error:
            raise unittest.SkipTest(str(error))

    def parse(self, text):
        with tempfile.NamedTemporaryFile("w", suffix=".csv", delete=False) as stream:
            stream.write(text)
            path = Path(stream.name)
        self.addCleanup(path.unlink)
        return self.analyze.load_cobosafe(path)

    def test_german_semicolon_decimal_comma_milliseconds(self):
        t, force = self.parse(
            "Zeit [ms];Kraft [N]\n0,0;0,0\n10,0;25,5\n20,0;100,0\n30,0;0,0\n")
        np.testing.assert_allclose(t, [0.0, 0.01, 0.02, 0.03])
        np.testing.assert_allclose(force, [0.0, 25.5, 100.0, 0.0])

    def test_english_comma_seconds(self):
        t, force = self.parse("Time (s),Force (N)\n0.0,0.0\n0.01,50.0\n0.02,0.0\n")
        np.testing.assert_allclose(t, [0.0, 0.01, 0.02])
        np.testing.assert_allclose(force, [0.0, 50.0, 0.0])

    def test_headerless_two_columns(self):
        t, force = self.parse("0;0\n1;40\n2;0\n")
        np.testing.assert_allclose(t, [0.0, 0.001, 0.002])
        np.testing.assert_allclose(force, [0.0, 40.0, 0.0])

    def test_onset_alignment_puts_first_crossing_at_zero(self):
        t = np.arange(0.0, 0.05, 0.001)
        force = np.zeros_like(t)
        force[20:30] = np.linspace(10.0, 100.0, 10)
        shifted, onset = self.analyze.align_cobosafe(t, force)
        self.assertAlmostEqual(shifted[onset], 0.0)
        self.assertGreaterEqual(force[onset], 0.05 * force.max())
        self.assertLess(force[onset - 1], 0.05 * force.max())

    def test_rejects_nonmonotonic_time(self):
        with self.assertRaises(ValueError):
            self.parse("t;f\n0;0\n2;1\n1;2\n")

    def test_compare_scores_bota_against_cobosafe(self):
        fields = ("time trial state region link velocity clearance penetration binding target "
                  "mass limit contacts spring damping displacement").split()
        rows = []
        for i in range(40):
            contact = 10 <= i < 20
            pulse = max(0.0, 1.0 - abs(i - 15) / 5.0) if contact else 0.0
            row = {f"Impact_{name}": "0" for name in fields}
            row.update({
                "Impact_time": str(i * 0.001), "Impact_trial": "1",
                "Impact_state": "Complete" if i == 39 else "Approach",
                "Impact_region": "right_hand", "Impact_link": "joint_7",
                "Impact_velocity": "0.1", "Impact_mass": "2.0",
                "Impact_contacts": "1" if contact else "0",
                "Impact_bota_normal_N": str(90.0 * pulse),
                "SMPLH_selected_point_observer_force_N": str(80.0 * pulse),
                "Impact_bota_sample_age_s": "0.001", "Impact_bota_timestamp": str(i)})
            rows.append(row)
        cobosafe_t = np.arange(40) * 0.001
        cobosafe_f = np.array([float(r["Impact_bota_normal_N"]) / 0.9 for r in rows])
        with tempfile.TemporaryDirectory() as tmp:
            summary = self.analyze.compare(
                rows, Path(tmp) / "trial", hardware=True, cobosafe=(cobosafe_t, cobosafe_f))
        self.assertAlmostEqual(summary["cobosafe_peak_N"], 100.0, places=5)
        self.assertAlmostEqual(summary["bota_to_cobosafe_peak_ratio"], 0.9, places=5)
        self.assertTrue(summary["cobosafe_in_calibrated_range"])
        self.assertGreater(summary["bota_rmse_N"], 0.0)


if __name__ == "__main__":
    unittest.main()
