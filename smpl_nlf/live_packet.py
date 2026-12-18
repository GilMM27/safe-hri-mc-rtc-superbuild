"""Serialize live SMPL poses for ROS 2."""

import struct

MAGIC = b'SMPLLV1\0'
HEADER = struct.Struct('<8sQQddII64s')
VERTEX_COUNT = 6890


def encode_packet(identity, session, sequence, source_time, received_at, valid, qpos, vertices):
    return HEADER.pack(MAGIC, session, sequence, source_time, received_at, int(valid),
                       VERTEX_COUNT, identity.encode()) + qpos + vertices
