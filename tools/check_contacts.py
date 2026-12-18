#!/usr/bin/env python3
"""Independent narrow-phase check for the exact URDF collision primitives.

Optional dependencies: numpy and mujoco. No Gazebo or ROS nodes needed.
"""
from pathlib import Path
import math
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np


def vec(seq):
    return ' '.join(map(str,seq))


def pose(elem):
    frame = elem.find('origin')
    if frame is None:
        return {}
    return {'pos':frame.get('xyz'), 'euler':frame.get('rpy')}


def model():
    root = Path(__file__).resolve().parents[1]
    robot = ET.parse(root/'src/basic_robot/urdf/wild_puma.urdf')
    links = {e.get('name'):e for e in robot.findall('link')}
    scene = ET.Element('mujoco')
    ET.SubElement(scene,'compiler',angle='radian',eulerseq='XYZ')
    ET.SubElement(ET.SubElement(scene,'option'),'flag',filterparent='disable')
    world = ET.SubElement(scene,'worldbody')
    bodies = {'base_frame':world}
    for j in robot.findall('joint'):
        name = j.find('child').get('link')
        parent = bodies[j.find('parent').get('link')]
        body = ET.SubElement(parent,'body',name=name,**pose(j))
        bodies[name] = body
        if j.get('type') != 'fixed':
            ET.SubElement(body,'joint',name=j.get('name'),type='hinge',axis=j.find('axis').get('xyz'))
        for col in links[name].findall('collision'):
            g = col.find('geometry')[0]
            if g.tag=='box':
                size = vec(np.fromstring(g.get('size'),sep=' ')/2)
            elif g.tag=='cylinder':
                size = vec([g.get('radius'),float(g.get('length'))/2])
            else:
                size = g.get('radius')
            ET.SubElement(body,'geom',name=name+'/'+col.get('name'),type=g.tag,size=size,**pose(col))
    return mj.MjModel.from_xml_string(ET.tostring(scene,encoding='unicode')), robot


def main():
    m,robot = model()
    d = mj.MjData(m)
    joints = [robot.find(f"joint[@name='j{i}']/limit") for i in range(1,7)]
    lo,hi = [np.array([float(j.get(k)) for j in joints]) for k in ('lower','upper')]
    rng = np.random.default_rng(560)
    poses = np.vstack((np.zeros(6),lo,hi,rng.uniform(lo,hi,(1000,6))))
    for q in poses:
        for i,angle in enumerate(q,1):
            d.joint(f'j{i}').qpos[0] = angle
        mj.mj_forward(m,d)
        for contact in d.contact:
            names = [m.geom(g).name for g in contact.geom]
            if any(name.startswith('puma_') for name in names) and contact.dist < -1e-6:
                raise RuntimeError(f'{names}: depth {-contact.dist*1e3:.4f} mm, pose {q}')
    print(f'PASS: {len(poses)} poses, no moving arm penetration deeper than 1 micrometre.')


if __name__ == '__main__':
    main()
