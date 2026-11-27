"""Create an isolated stationary-Kinova scene from an installed MJCF and SMPL cache."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET


def create(robot,cache,output):
    root=ET.parse(robot).getroot();human=ET.parse(cache/'human.xml').getroot()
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
