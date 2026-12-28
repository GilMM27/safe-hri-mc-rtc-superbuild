"""Build desktop region hulls and their display from human_description assets."""

from itertools import combinations
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull


# Bounds are in the stock link frames, in metres. +X is anterior and +Z is up.
# The head/torso neck pieces overlap around the Head_0 pivot (-.025, 0, .525).
# Adjacent torso pieces overlap slightly at their cuts.
REGION_HULLS = {
    'ISOFace': ('HeadLink', dict(x_min=.035, z_max=.095)),
    'ISOSkull': ('HeadLink', dict(x_max=.045, z_min=-.025)),
    'ISOForehead': ('HeadLink', dict(z_min=.085)),
    'ISOFrontNeckHead': ('HeadLink', dict(x_min=-.005, z_max=-.015)),
    'ISORearNeckHead': ('HeadLink', dict(x_max=.005, z_max=-.015)),
    'ISOFrontNeckBase': ('TorsoLink', dict(x_min=-.030, z_min=.455)),
    'ISORearNeckBase': ('TorsoLink', dict(x_max=-.020, z_min=.435)),
    'ISOChest': ('TorsoLink', dict(x_min=-.015, z_min=.225, z_max=.475)),
    'ISOAbdomen': ('TorsoLink', dict(x_min=-.015, z_max=.235)),
    'ISOBack': ('TorsoLink', dict(x_max=-.005, z_max=.475)),
    'ISOLeftShoulder': ('TorsoLink', dict(y_min=.115, z_min=.29, z_max=.475)),
    'ISORightShoulder': ('TorsoLink', dict(y_max=-.115, z_min=.29, z_max=.475)),
}

STOCK_WRISTS = {'LWrist': 'LHandLink', 'RWrist': 'RHandLink'}


def read_hull(path):
    with path.open() as stream:
        next(stream)
        count = int(next(stream).split()[0])
        points = np.loadtxt(stream, max_rows=count)
    if points.shape != (count, 3) or not np.isfinite(points).all():
        raise ValueError(f'Invalid SCH hull points in {path}')
    return points


def clip_hull(points, **bounds):
    """Intersect a convex hull with axis-aligned planes, adding cut vertices."""
    for bound, limit in bounds.items():
        axis = 'xyz'.index(bound[0])
        offset = points[:, axis] - limit
        inside = offset <= 0 if bound.endswith('max') else offset >= 0
        if inside.all():
            continue
        hull = ConvexHull(points)
        edges = np.unique(np.sort(np.concatenate(
            [hull.simplices[:, pair] for pair in combinations(range(3), 2)]
        ), axis=1), axis=0)
        start, end = edges[inside[edges[:, 0]] != inside[edges[:, 1]]].T
        fraction = offset[start] / (offset[start] - offset[end])
        cut = points[start] + fraction[:, None] * (points[end] - points[start])
        cut[:, axis] = limit
        points = np.unique(np.vstack((points[inside], cut)), axis=0)
    return points[ConvexHull(points).vertices]


def write_sch_hull(path, points):
    hull = ConvexHull(points)
    with path.open('w') as stream:
        stream.write(f'3\n{len(points)} {len(hull.simplices)} 0\n')
        np.savetxt(stream, points)
        for triangle, plane in zip(hull.simplices, hull.equations):
            a, b, c = points[triangle]
            if np.dot(np.cross(b - a, c - a), plane[:3]) < 0:
                triangle = triangle[[0, 2, 1]]
            stream.write('    - normal: ' + ' '.join(map(str, plane[:3])) + '\n')
            stream.write('    - vertices: ' + ' '.join(f'p{i}' for i in triangle) + '\n')


def create_human_scene(description, regions, output):
    root = ET.Element('mujoco')
    assets = ET.SubElement(root, 'asset')
    world = ET.SubElement(root, 'worldbody')
    stock = description / 'convex'
    additional = {}
    for name in sorted({hull for hulls in regions.values() for hull in hulls}):
        if name in REGION_HULLS:
            parent, bounds = REGION_HULLS[name]
            vertices = clip_hull(read_hull(stock / f'{parent}-ch.txt'), **bounds)
            path = output.parent / f'{name}-ch.txt'
            write_sch_hull(path, vertices)
            additional[name] = {'Body': parent, 'File': str(path.resolve())}
        else:
            path = stock / f'{name}-ch.txt'
            points = read_hull(path)
            vertices = points[ConvexHull(points).vertices]
            if name in STOCK_WRISTS:
                additional[name] = {'Body': STOCK_WRISTS[name], 'File': str(path.resolve())}
        ET.SubElement(assets, 'mesh', name=name, vertex=' '.join(map(str, vertices.ravel())))
        body = ET.SubElement(world, 'body', name=name, mocap='true', pos='0 0 -20')
        ET.SubElement(body, 'geom', type='mesh', mesh=name, name=name,
                      contype='0', conaffinity='0', rgba='.25 .68 .82 .85', group='2')
    ET.ElementTree(root).write(output)
    return additional
