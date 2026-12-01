"""Live recorder must preserve complete ordered dense frames on exit."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from .test_pipeline import PANORAMICS_ROOT
from smpl_nlf.panoramics import use_checkout

if PANORAMICS_ROOT:
    use_checkout(Path(PANORAMICS_ROOT))
    from pano2kinematics.methods.v2.outputs import V2OutputWriter
    from smpl_nlf.async_output import AsyncV2OutputWriter



@unittest.skipUnless(PANORAMICS_ROOT, 'Set PANORAMICS_ROOT for private recorder tests')
class TestAsyncOutput(unittest.TestCase):
    def test_drains_all_frames_in_order_and_snapshots_arrays(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            values = np.arange(12, dtype=np.float32).reshape(4, 3)
            with AsyncV2OutputWriter(root) as writer:
                for index in range(20):
                    values[:] = index
                    writer.write_frame(index, {'points': values},
                                       {'frame_index': index, 'timestamp_s': index / 30})
                values[:] = -1
            rows = [json.loads(line) for line in (root / 'frames.jsonl').read_text().splitlines()]
            self.assertEqual([row['frame_index'] for row in rows], list(range(20)))
            for index, row in enumerate(rows):
                with np.load(root / row['prediction_path']) as frame:
                    np.testing.assert_array_equal(frame['points'], np.full((4, 3), index))

    def test_worker_failure_reaches_producer(self):
        original = V2OutputWriter.write_frame
        def fail_at_two(writer, frame_index, prediction, metadata):
            if frame_index == 2:
                raise OSError('recording failed')
            return original(writer, frame_index, prediction, metadata)
        with tempfile.TemporaryDirectory() as folder:
            with patch.object(V2OutputWriter, 'write_frame', fail_at_two):
                with self.assertRaisesRegex(RuntimeError, 'Background recording failed'):
                    with AsyncV2OutputWriter(Path(folder)) as writer:
                        for index in range(12):
                            writer.write_frame(index, {'value': np.array([index])},
                                               {'frame_index': index})


if __name__ == '__main__':
    unittest.main()
