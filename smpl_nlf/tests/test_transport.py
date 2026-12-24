import json
import os
from pathlib import Path
import struct
import subprocess
import tempfile
import time
import unittest
from uuid import uuid4

from smpl_nlf.live_packet import HEADER, VERTEX_COUNT, encode_packet

PROBE = os.environ.get('SMPL_NLF_PROBE')


@unittest.skipUnless(PROBE, 'Requires the native live input probe')
class TransportContracts(unittest.TestCase):
    def test_ros_transport_expiry_invalidity_and_identity(self):
        from smpl_nlf.ros_pose import PosePublisher

        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            identity = 'a' * 64
            (root / 'live_identity.txt').write_text(identity)
            topic = f'/smpl_nlf/test_{uuid4().hex}/pose'
            env = dict(os.environ, SMPL_NLF_ROS_TOPIC=topic, SMPL_LIVE_TIMEOUT_S='.4')
            qpos = struct.pack('<99f', 1, 0, 1, *([1, 0, 0, 0] * 24))
            vertices = bytes(VERTEX_COUNT * 3 * 4)
            publisher = PosePublisher(topic)
            self.addCleanup(publisher.close)

            def send(sequence, valid=True, session=12, identity=identity):
                packet = encode_packet(identity, session, sequence, float(sequence),
                                       time.monotonic(), valid, qpos, vertices)
                self.assertEqual(len(packet), HEADER.size + len(qpos) + len(vertices))
                publisher.publish(packet)
                return packet

            with subprocess.Popen([PROBE, str(root / 'smplh_cache.bin')], stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, text=True, env=env) as process:
                def poll():
                    process.stdin.write('poll\n')
                    process.stdin.flush()
                    return json.loads(process.stdout.readline())

                def wait_for(predicate, packet):
                    deadline = time.monotonic() + 2
                    state = poll()
                    while not predicate(state) and time.monotonic() < deadline:
                        publisher.publish(packet)
                        state = poll()
                    self.assertTrue(predicate(state), state)
                    return state

                try:
                    self.assertFalse(poll()['fresh'])
                    deadline = time.monotonic() + 5
                    while not publisher.publisher.get_subscription_count() and time.monotonic() < deadline:
                        time.sleep(.02)
                    self.assertGreater(publisher.publisher.get_subscription_count(), 0)
                    time.sleep(.2)

                    state = wait_for(lambda state: state['sequence'] == 1, send(1))
                    self.assertTrue(state['fresh'])
                    self.assertEqual(state['root_x'], 1)
                    initial_continuity = state['continuity']
                    time.sleep(.45)
                    self.assertFalse(poll()['fresh'])

                    state = wait_for(lambda state: state['sequence'] == 2, send(2, False))
                    self.assertFalse(state['fresh'])
                    self.assertTrue(state['have_pose'])
                    self.assertEqual(state['root_x'], 1)
                    self.assertGreater(state['continuity'], initial_continuity)
                    interrupted_continuity = state['continuity']
                    state = wait_for(lambda state: state['sequence'] == 3, send(3))
                    self.assertTrue(state['fresh'])
                    self.assertGreater(state['continuity'], interrupted_continuity)
                    state = wait_for(lambda state: state['rejected'] > 0, send(4, identity='b' * 64))
                    self.assertEqual(state['sequence'], 3)
                    send(2)
                    time.sleep(.1)
                    self.assertEqual(poll()['sequence'], 3)

                    state = wait_for(lambda state: state['sequence'] == 1, send(1, False, session=13))
                    self.assertFalse(state['fresh'])
                    self.assertTrue(state['have_pose'])
                    state = wait_for(lambda state: state['sequence'] == 2, send(2, session=13))
                    self.assertTrue(state['fresh'])
                    continuity = state['continuity']
                    state = wait_for(lambda state: state['sequence'] == 3, send(3, session=13))
                    self.assertTrue(state['fresh'])
                    self.assertEqual(state['continuity'], continuity)
                    self.assertEqual(list(root.iterdir()), [root / 'live_identity.txt'])
                finally:
                    process.stdin.write('quit\n')
                    process.stdin.flush()
                    process.wait(timeout=3)
