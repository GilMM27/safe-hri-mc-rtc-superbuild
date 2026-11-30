"""Create an isolated stationary-Kinova scene from an installed MJCF and SMPL cache."""
import argparse
import os
from pathlib import Path
import xml.etree.ElementTree as ET

from scipy.spatial.transform import Rotation

from .placement import resolve_placement


def set_camera_marker(human_xml, placement):
    """Keep the visible camera marker in the MJCF actually loaded by mc_mujoco."""
    _, position, _ = resolve_placement(placement)
    tree = ET.parse(human_xml)
    world = tree.getroot().find('worldbody')
    if world is None:
        raise ValueError('Human MJCF has no worldbody')
    for old in world.findall("body[@name='camera_pose_marker']"):
        world.remove(old)
    if position is not None:
        rotation, _, _ = resolve_placement(placement)
        quaternion = Rotation.from_matrix(rotation).as_quat()[[3, 0, 1, 2]]
        fmt = lambda values: ' '.join(format(float(value), '.12g') for value in values)
        body = ET.SubElement(world, 'body', name='camera_pose_marker',
                             pos=fmt(position), quat=fmt(quaternion))
        ET.SubElement(body, 'geom', name='camera_pose_center', type='sphere',
                      size='.025', rgba='1 .85 .15 1', group='2', contype='0', conaffinity='0')
        for axis, color, endpoint in (
            ('x', '1 .2 .2 1', '.12 0 0'),
            ('y', '.2 1 .2 1', '0 .12 0'),
            ('z', '.2 .45 1 1', '0 0 .12'),
        ):
            ET.SubElement(body, 'geom', name=f'camera_pose_{axis}', type='capsule',
                          size='.006', fromto=f'0 0 0 {endpoint}', rgba=color,
                          group='2', contype='0', conaffinity='0')
    temporary = human_xml.with_name(human_xml.name + '.camera.tmp')
    try:
        tree.write(temporary)
        os.replace(temporary, human_xml)
    finally:
        temporary.unlink(missing_ok=True)


def create(robot,cache,output):
    root=ET.parse(robot).getroot();human=ET.parse(cache/'human.xml').getroot()
    for mesh in human.findall('./asset/mesh'):
        mesh.set('file', str((cache / mesh.get('file')).resolve()))
    compiler=root.find('compiler');meshdir=compiler.get('meshdir','')
    for mesh in root.findall('./asset/mesh'):
        mesh.set('file',str((robot.parent/meshdir/mesh.get('file')).resolve()))
    compiler.attrib.pop('meshdir',None)
    names={element.get('name') for element in root.iter() if element.get('name')}
    # Prefix robot elements and their references; retain classes/defaults unchanged.
    for element in root.iter():
        for key,value in list(element.attrib.items()):
            if key not in ('class','childclass','file') and value in names:
                element.set(key,'kinova_'+value)
    for section in ('asset','worldbody'):
        target=root.find(section)
        if target is None:target=ET.SubElement(root,section)
        for element in human.find(section):target.append(element)
    # Robot is held by restoring its initial qpos, with no dynamics integration.
    ET.ElementTree(root).write(output)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('robot','cache','output'):p.add_argument('--'+key,type=Path,required=True)
    args=p.parse_args();create(args.robot,args.cache,args.output)

if __name__=='__main__':main()
