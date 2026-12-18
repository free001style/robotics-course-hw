"""Offline cross-checks. No ROS daemon, simulator or network required."""
from pathlib import Path
import math
import runpy
import xml.etree.ElementTree as ET

import numpy as np

P = Path(__file__).resolve().parents[1]
MODEL = ET.parse(P/'models/wild_puma/model.sdf').find('model')
ROBOT = ET.parse(P/'urdf/wild_puma.urdf').getroot()
JOINTS = {j.get('name'):j for j in ROBOT.findall('joint')}
LINKS = {l.get('name'):l for l in ROBOT.findall('link')}
ARM = {f'j{i}' for i in range(1,7)}
WHEELS = {j for j in JOINTS if j.endswith('_wheel_joint')}


def numbers(s):
    return np.array([float(x) for x in s.split()])


def matrix(xyz, rpy):
    x,y,z = rpy
    cx,cy,cz = np.cos(rpy)
    sx,sy,sz = np.sin(rpy)
    return np.array([[cy*cz, sx*sy*cz-cx*sz, cx*sy*cz+sx*sz, xyz[0]],
                     [cy*sz, sx*sy*sz+cx*cz, cx*sy*sz-sx*cz, xyz[1]],
                     [-sy, sx*cy, cx*cy, xyz[2]], [0,0,0,1.]])


def origin(node):
    o = node.find('origin')
    if o is None:
        return np.eye(4)
    return matrix(numbers(o.get('xyz')),numbers(o.get('rpy')))


def fk(q):
    transforms = {'base_frame': np.eye(4)}
    for j in JOINTS.values():
        parent,child = (j.find(k).get('link') for k in ('parent','child'))
        assert parent in transforms and child not in transforms
        t = transforms[parent] @ origin(j)
        if j.get('name') in ARM:
            angle = q[int(j.get('name')[1:])-1]
            axis = numbers(j.find('axis').get('xyz'))
            t = t @ matrix([0]*3, axis*angle)
        transforms[child] = t
    return transforms


def test_reproducibility_and_assets():
    gen = runpy.run_path(str(P/'description/generate.py'))
    for f,root in gen['generate']().items():
        assert (P/f).read_text() == gen['render'](root)
    for m in ROBOT.findall('.//mesh'):
        path = m.get('filename')
        assert path.startswith('package://basic_robot/')
        assert (P/path.split('/',3)[-1]).stat().st_size > 100
    for uri in MODEL.findall('.//mesh/uri'):
        assert uri.text.startswith('model://')
        parts = uri.text.split('/',3)
        file = P/parts[3] if parts[2]=='basic_robot' else P/'models'/parts[2]/parts[3]
        assert file.is_file()
    assert ET.parse(P/'worlds/lab.sdf').findtext('world/include/uri') == 'model://wild_puma'


def test_frames_and_mount():
    assert len(JOINTS)==len(LINKS)-1==len(ROBOT.findall('joint'))
    assert set(fk([0]*6)) == set(LINKS)
    assert set(LINKS)-{'base_frame'} == {e.get('name') for e in MODEL.findall('link')}
    assert set(JOINTS)-{'base_frame_joint'} == {e.get('name') for e in MODEL.findall('joint')}
    for sj in MODEL.findall('joint'):
        uj = JOINTS[sj.get('name')]
        for tag in ('parent','child'):
            assert uj.find(tag).get('link') == sj.findtext(tag)
        assert sj.find('pose').get('relative_to') == sj.findtext('parent')
        child = MODEL.find("link[@name='%s']" % sj.findtext('child'))
        assert child.find('pose').get('relative_to') == sj.get('name')
        assert np.allclose(numbers(child.findtext('pose')), 0)
        pose = numbers(sj.findtext('pose'))
        assert np.allclose(origin(uj),matrix(pose[:3],pose[3:]))
        if sj.get('type') != 'fixed':
            assert np.allclose(numbers(sj.findtext('axis/xyz')),numbers(uj.find('axis').get('xyz')))
    mount = JOINTS['puma_mount']
    assert mount.get('type')=='fixed' and mount.find('parent').get('link')=='top_chassis_link'
    plate = LINKS['top_chassis_link'].find('collision')
    top = origin(plate)[2,3] + numbers(plate.find('geometry/box').get('size'))[2]/2
    foot = LINKS['puma_link1'].find("collision[@name='foot']")
    base = origin(mount)[2,3] + origin(foot)[2,3] - float(foot.find('geometry/cylinder').get('length'))/2
    assert math.isclose(top, base, abs_tol=1e-8)
    assert float(foot.find('geometry/cylinder').get('radius')) < .060
    t = fk([0]*6)
    assert np.allclose(t['puma_link7'][:3,3],[.4318/4,-.1501/4,.0145+top+(.6718-.4331-.0558)/4])
    assert np.allclose(t['puma_link2'][:3,:3] @ [0,1,0],[0,0,1])
    for name in WHEELS:
        frame = t[JOINTS[name].find('child').get('link')]
        assert math.isclose(frame[2,3],-.030,abs_tol=1e-8)


def test_inertia():
    for link in MODEL.findall('link'):
        assert link.find('collision') is not None
        u = LINKS[link.get('name')].find('inertial')
        mass = float(link.findtext('inertial/mass'))
        assert math.isfinite(mass) and mass>0 and mass==float(u.find('mass').get('value'))
        i = {e.tag:float(e.text) for e in link.find('inertial/inertia')}
        assert i == {k:float(v) for k,v in u.find('inertia').attrib.items()}
        moments = np.linalg.eigvalsh([[i['i'+a+b] if a<=b else i['i'+b+a] for b in 'xyz'] for a in 'xyz'])
        assert np.isfinite(moments).all() and moments[0]>0
        assert moments[0]+moments[1]>=moments[2]-1e-12


def test_controllers():
    assert len(WHEELS)==6
    ap = MODEL.find("plugin[@name='ArduPilotPlugin']")
    assert ap.findtext('imuName')==MODEL.find('.//sensor').get('name')
    controls = ap.findall('control')
    assert len(controls)==6 and {x.findtext('jointName') for x in controls}==WHEELS
    for c in controls:
        assert c.get('channel')==('0' if '_left_' in c.findtext('jointName') else '2')
    drivers = [p for p in MODEL.findall('plugin') if p.get('name').endswith('JointPositionController')]
    assert len(drivers)==6 and {p.findtext('joint_name') for p in drivers}==ARM
    for p in drivers:
        assert p.findtext('topic')==f"/arm/{p.findtext('joint_name')}/cmd_pos"
    states = MODEL.find("plugin[@name='gz::sim::systems::JointStatePublisher']")
    assert {e.text for e in states.findall('joint_name')}==ARM|WHEELS
    assert MODEL.find("plugin[@name='gz::sim::systems::OdometryPublisher']").findtext('robot_base_frame')=='base_frame'


def test_static_margin_and_clearance():
    masses,centers={},{}
    for name,link in LINKS.items():
        if name != 'base_frame':
            inertia = link.find('inertial')
            masses[name] = float(inertia.find('mass').get('value'))
            centers[name] = origin(inertia)[:,3]
    ranges = [JOINTS[f'j{i}'].find('limit') for i in range(1,7)]
    lo,hi = [np.array([float(j.get(k)) for j in ranges]) for k in ('lower','upper')]
    margin, clearance = 1.,1.
    rng = np.random.default_rng(560)
    for q in np.vstack((np.zeros(6),lo,hi,rng.uniform(lo,hi,(1000,6)))):
        tr = fk(q)
        com = sum((tr[n] @ centers[n])[:3]*m for n,m in masses.items())/sum(masses.values())
        margin = min(margin, .15-abs(com[0]), .12-abs(com[1]))
        for i in range(2,8):
            name = f'puma_link{i}'
            col = LINKS[name].find('collision')
            w = tr[name] @ origin(col)
            g = col.find('geometry')[0]
            if g.tag=='box':
                half = np.abs(w[2,:3]) @ numbers(g.get('size'))/2
            elif g.tag=='sphere':
                half = float(g.get('radius'))
            else:
                half = abs(w[2,2])*float(g.get('length'))/2 + np.linalg.norm(w[2,:2])*float(g.get('radius'))
            # Conservative horizontal plane through the highest point of any wheel.
            clearance = min(clearance,w[2,3]-half-.033)
    print(f'Mass {sum(masses.values()):.6f} kg. Static edge margin {margin*1000:.2f} mm. '
          f'Moving solids above chassis {clearance*1000:.2f} mm.')
    assert margin>.09 and clearance>.010


if __name__ == '__main__':
    for name,fun in list(globals().items()):
        if name.startswith('test_'):
            fun()
            print(name, 'OK')
