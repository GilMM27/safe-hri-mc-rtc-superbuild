import json
import os
from pathlib import Path
import struct
import subprocess
import tempfile
import time
import unittest

from smpl_nlf.live_packet import HEADER, VERTEX_COUNT, publish_packet

PROBE = os.environ.get('SMPL_NLF_PROBE')


@unittest.skipUnless(PROBE, 'Requires the native live input probe')
class TransportContracts(unittest.TestCase):
    def test_atomic_transport_expiry_invalidity_and_identity(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            identity = 'a' * 64
            (root / 'live_identity.txt').write_text(identity)
            packet = root / 'latest.bin'
            env = dict(os.environ, SMPL_LIVE_PATH=str(packet), SMPL_LIVE_TIMEOUT_S='.1')
            qpos = struct.pack('<99f', 1, 0, 1, *([1, 0, 0, 0] * 24))
            vertices = bytes(VERTEX_COUNT * 3 * 4)

            def send(sequence, valid=True, session=12, identity=identity):
                publish_packet(packet, identity, session, sequence, float(sequence),
                               time.monotonic(), valid, qpos, vertices)

            with subprocess.Popen([PROBE, str(root / 'smplh_cache.bin')], stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, text=True, env=env) as process:
                def poll():
                    process.stdin.write('poll\n')
                    process.stdin.flush()
                    return json.loads(process.stdout.readline())

                self.assertFalse(poll()['fresh'])
                send(1)
                state = poll()
                self.assertTrue(state['fresh'])
                self.assertEqual(state['root_x'], 1)
                time.sleep(.12)
                self.assertFalse(poll()['fresh'])

                send(2, False)
                state = poll()
                self.assertFalse(state['fresh'])
                self.assertTrue(state['have_pose'])
                self.assertEqual(state['root_x'], 1)
                send(3)
                self.assertTrue(poll()['fresh'])
                send(4, identity='b' * 64)
                state = poll()
                self.assertEqual(state['sequence'], 3)
                self.assertGreater(state['rejected'], 0)
                send(2)
                self.assertEqual(poll()['sequence'], 3)

                send(1, False, session=13)
                state = poll()
                self.assertFalse(state['fresh'])
                self.assertTrue(state['have_pose'])
                self.assertEqual(state['root_x'], 1)
                send(2, session=13)
                state = poll()
                self.assertEqual(state['sequence'], 2)
                self.assertTrue(state['fresh'])
                self.assertEqual(packet.stat().st_size, HEADER.size + len(qpos) + len(vertices))
                process.stdin.write('quit\n')
                process.stdin.flush()
                process.wait(timeout=3)
