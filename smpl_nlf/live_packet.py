"""Serialize live SMPL poses for ROS and local replay."""

import os
from pathlib import Path
import struct

MAGIC = b'SMPLLV1\0'
HEADER = struct.Struct('<8sQQddII64s')
VERTEX_COUNT = 6890


def encode_packet(identity, session, sequence, source_time, received_at, valid, qpos, vertices):
    return HEADER.pack(MAGIC, session, sequence, source_time, received_at, int(valid),
                       VERTEX_COUNT, identity.encode()) + qpos + vertices


def publish_packet(path, identity, session, sequence, source_time, received_at, valid, qpos, vertices):
    """Publish a header and little-endian float32 payloads validated by the producer."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f'{path.name}.{os.getpid()}.tmp')
    temporary.write_bytes(encode_packet(identity, session, sequence, source_time,
                                        received_at, valid, qpos, vertices))
    os.replace(temporary, path)
