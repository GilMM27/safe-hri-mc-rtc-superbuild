"""Build display meshes directly from the SCH human_description assets."""

import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull


def create_human_scene(description, regions, output):
    root = ET.Element('mujoco')
    assets = ET.SubElement(root, 'asset')
    world = ET.SubElement(root, 'worldbody')
    for name in sorted({hull for hulls in regions.values() for hull in hulls}):
        with (description / 'convex' / f'{name}-ch.txt').open() as stream:
            next(stream)
            count = int(next(stream).split()[0])
            points = np.loadtxt(stream, max_rows=count)
        if points.shape != (count, 3) or not np.isfinite(points).all():
            raise ValueError(f'Invalid SCH hull points for {name}')
        hull = ConvexHull(points)
        vertices = points[hull.vertices]
        ET.SubElement(assets, 'mesh', name=name, vertex=' '.join(map(str, vertices.ravel())))
        body = ET.SubElement(world, 'body', name=name, mocap='true', pos='0 0 -20')
        ET.SubElement(body, 'geom', type='mesh', mesh=name, name=name,
                      contype='0', conaffinity='0', rgba='.25 .68 .82 .85', group='2')
    ET.ElementTree(root).write(output)
