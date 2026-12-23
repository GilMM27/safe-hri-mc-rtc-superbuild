"""Verify the CBSF spring and isolated impact at two integration steps."""
from pathlib import Path
import unittest

try:
    import mujoco as mj
except ImportError:
    mj = None

FIXTURE = Path(__file__).resolve().parents[1] / "experiments/cbsf/fixture.xml"


@unittest.skipIf(mj is None, "requires MuJoCo")
class FixtureTest(unittest.TestCase):
    def model(self, dt):
        model = mj.MjModel.from_xml_string(f"""
        <mujoco>
          <option timestep="{dt}" gravity="0 0 0" integrator="implicitfast"/>
          <worldbody>
            {FIXTURE.read_text()}
            <body pos=".52 .00135 .323">
              <joint type="slide" axis="0 0 -1"/>
              <geom type="sphere" size=".01" mass="6.49"/>
            </body>
          </worldbody>
        </mujoco>""")
        return model, mj.MjData(model)

    def test_spring(self):
        m, d = self.model(.001)
        d.qpos[0] = .001
        mj.mj_forward(m, d)
        self.assertAlmostEqual(d.qfrc_spring[0], -75)

    def test_timestep(self):
        peaks = []
        for dt in (.001, .0005):
            m, d = self.model(dt)
            d.qvel[1] = .05
            peak = 0
            for _ in range(round(.08 / dt)):
                mj.mj_step(m, d)
                peak = max(peak, -d.qfrc_spring[0])
            self.assertGreater(peak, 0)
            self.assertLess(d.qvel[1], 0)
            peaks.append(peak)
        self.assertLess(abs(peaks[0] / peaks[1] - 1), .05)


if __name__ == "__main__":
    unittest.main()
