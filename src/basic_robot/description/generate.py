#!/usr/bin/env python3
"""Build a Gazebo model and an equivalent URDF tree from one set of frames."""
import argparse
from copy import deepcopy
from math import pi
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
S = 0.25
H = pi / 2
ZERO = (0., 0., 0.)
PLATE = 0.01704  # plane of the top deck in top_chassis_with_standoffs.dae
COLORS = {'black': (.30, .36, .44), 'steel': (.75, .79, .84),
          'blue': (.095, .42, .84), 'gold': (.98, .51, .08),
          'white': (.83, .88, .91), 'tire': (.145, .16, .19)}


def fmt(seq):
    return ' '.join(f'{v:.12g}' for v in seq)


def put(parent, key, text=None, **kw):
    node = ET.SubElement(parent, key, **kw)
    if text is not None:
        node.text = str(text)
    return node


def replace(parent, tag):
    for sub in parent.findall(tag):
        parent.remove(sub)


def scaled(seq):
    return tuple(S * n for n in seq)


def shade(v, color):
    replace(v, 'material')
    mat = put(v, 'material')
    for key in ('ambient', 'diffuse'):
        put(mat, key, fmt((*COLORS[color], 1)))


def solid(node, shape, dims):
    geo = put(put(node, 'geometry'), shape)
    if shape == 'box':
        put(geo, 'size', fmt(dims))
    else:
        put(geo, 'radius', dims[0])
        if shape == 'cylinder':
            put(geo, 'length', dims[1])


def body(link, mass, shape, dims, center=ZERO, rot=ZERO):
    """Single homogeneous primitive in its principal frame, SI units."""
    replace(link, 'inertial')
    replace(link, 'collision')
    col = put(link, 'collision', name=link.get('name') + '_solid')
    put(col, 'pose', fmt(center + rot))
    solid(col, shape, dims)
    iner = put(link, 'inertial')
    put(iner, 'pose', fmt(center + rot))
    put(iner, 'mass', f'{mass:.12g}')
    if shape == 'cylinder':
        r, h = dims
        a = b = mass * (3*r*r + h*h) / 12
        c = mass * r*r / 2
    elif shape == 'box':
        x, y, z = dims
        a, b, c = [mass * (i*i + j*j) / 12 for i, j in ((y,z), (x,z), (x,y))]
    elif shape == 'sphere':
        a = b = c = 0.4 * mass * dims[0]**2
    else:
        raise ValueError(shape)
    tensor = put(iner, 'inertia')
    for label, v in zip(('ixx','ixy','ixz','iyy','iyz','izz'), (a,0,0,b,0,c)):
        put(tensor, label, f'{v:.12g}')
    return col


def attach(m, parent, child, joint, xyz, rpy=ZERO, axis=None, limits=None):
    j = put(m, 'joint', name=joint, type='revolute' if axis else 'fixed')
    put(j, 'pose', fmt(xyz + rpy), relative_to=parent)
    put(j, 'parent', parent)
    put(j, 'child', child)
    if axis:
        ax = put(j, 'axis')
        put(ax, 'xyz', fmt(axis))
        lim = put(ax, 'limit')
        for k, v in zip(('lower', 'upper', 'effort', 'velocity'), limits):
            put(lim, k, v)
        put(put(ax, 'dynamics'), 'damping', 0.0002)
    link = put(m, 'link', name=child)
    put(link, 'pose', '0 0 0 0 0 0', relative_to=joint)
    return link


def platform(m):
    # The IMU is physically on the chassis. No zero-range revolute joint.
    imu = m.find("link[@name='imu_link']")
    base = m.find("link[@name='base_link']")
    base.append(deepcopy(imu.find('sensor')))
    m.remove(imu)
    m.remove(m.find("joint[@name='wildthumper/imu_joint']"))
    for j in m.findall('joint'):
        name = j.get('name')
        if 'motor_asm' in name:
            # Rigid suspension on the flat test stand. All axles at z=-30 mm.
            j.set('type', 'fixed')
            replace(j, 'physics')
            if name.startswith('mid_'):
                pose = j.find('pose')
                pose.text = pose.text.replace('-0.015', '-0.005')
        if j.get('type') == 'fixed':
            replace(j, 'axis')
        else:
            j.find('axis/dynamics/damping').text = '0.002'
            lim = j.find('axis/limit')
            put(lim, 'effort', 2)
            put(lim, 'velocity', 26)
    for link in m.findall('link'):
        name = link.get('name')
        if name == 'base_link':
            # Battery and electronics inside the deck posts.
            replace(link, 'visual')
            col = body(link, .42, 'box', (.235,.078,.022), (0,0,.012))
            v = put(link, 'visual', name='battery')
            v.extend(deepcopy(list(col)))
            shade(v, 'black')
        elif name == 'top_chassis_link':
            body(link, .2, 'box', (.38,.12,.004), (0,0,PLATE-.002))
        elif 'motor_asm' in name:
            side = 1 if '_left_' in name else -1
            body(link, .1, 'cylinder', (.016,.027), (0,side*.044,0), (H,0,0))
        elif '_wheel_link' in name:
            col = body(link, .19, 'cylinder', (.063,.060), ZERO, (H,0,0))
            ode = put(put(put(col, 'surface'), 'friction'), 'ode')
            for k in ('mu', 'mu2'):
                put(ode, k, 0.86 if name.startswith('mid_') else 0.64)
        else:
            size = tuple(map(float,link.findtext('collision/geometry/box/size').split()))
            body(link, .2, 'box', size)
        for v in link.findall('visual'):
            uri = v.findtext('geometry/mesh/uri', '')
            if uri:
                color = 'tire' if 'tyre' in uri else 'steel' if 'rim' in uri else 'black'
                shade(v, color)
    # Keep the original IMU, JSON transforms, PWM mapping and six motor PIDs.
    # No extra ROS or Gazebo force writer on any wheel.
    for p in list(m.findall('plugin')):
        if p.get('name').endswith('ApplyJointForce'):
            m.remove(p)
    odom = m.find("plugin[@name='gz::sim::systems::OdometryPublisher']")
    odom.find('robot_base_frame').text = 'base_frame'
    put(odom, 'odom_topic', '/odom')
    put(odom, 'tf_topic', '/tf')
    put(odom, 'odom_publish_frequency', 50)


def arm(m):
    # XYZ and mesh offsets below are expressed in the lab Puma's original
    # metre units. The same scale applies to every translation and every STL.
    names = [f'puma_link{i}' for i in range(1,8)]
    pedestal = attach(m, 'top_chassis_link', names[0], 'puma_mount', (0,0,PLATE))
    links = [pedestal]
    frames = [
        ((0,0,.6718), (H,0,0), (0,1,0), (-2.60,2.60,2.,1.0)),
        ((0,0,.1501), ZERO, (0,0,1), (-.12,1.05,2.,1.0)),
        ((.4318,0,.0406), (0,0,-H), (0,0,1), (-.48,1.12,1.,1.0)),
        ((.3621,0,-.0406), (H,0,H), (0,0,1), (-1.5,1.5,.4,1.0)),
        ((0,0,.071), (H,0,0), (0,0,1), (-1.1,1.1,.4,1.0)),
        ((0,.0558,0), (-H,0,0), (0,0,1), (-1.5,1.5,.3,1.0))]
    for i, (xyz, rpy, axis, lim) in enumerate(frames, 1):
        links.append(attach(m, names[i-1], names[i], f'j{i}', scaled(xyz), rpy, axis, lim))
        plugin = put(m, 'plugin', filename='gz-sim-joint-position-controller-system',
                     name='gz::sim::systems::JointPositionController')
        for k, v in [('joint_name',f'j{i}'), ('topic',f'/arm/j{i}/cmd_pos'),
                     ('use_velocity_commands','true'), ('cmd_max',.85), ('cmd_min',-.85)]:
            put(plugin,k,v)
    visuals = [(ZERO,(0,0,H)), ((0,0,-.1),ZERO), ((0,0,.0435),ZERO),
               ((0,0,-.0406),ZERO), (ZERO,(0,0,H)), (ZERO,(pi,0,H)), ((0,0,-.010),ZERO)]
    solids = [
        (8.,'cylinder',(.081,.590),(0,0,.295)),
        (4.5,'cylinder',(.071,.240),(0,0,.030)),
        (2.5,'box',(.620,.133,.090),(.165,0,.093)),
        (2.5,'box',(.477,.098,.054),(.122,0,-.0406)),
        (.6,'cylinder',(.038,.044),(0,0,.022)),
        (.3,'sphere',(.024,),ZERO),
        (.1,'cylinder',(.025,.010),(0,0,-.005))]
    for i,(link, (off,rot), (mass,shape,dims,com), color) in enumerate(zip(
            links, visuals, solids, ('blue','gold','white','blue','gold','white','gold')), 1):
        v = put(link,'visual',name=f'arm_mesh_{i}')
        put(v,'pose',fmt(scaled(off)+rot))
        mesh = put(put(v,'geometry'),'mesh')
        put(mesh,'uri',f'model://basic_robot/meshes/puma_link{i}.stl')
        put(mesh,'scale',fmt((.0254*S,)*3))
        shade(v,color)
        body(link, mass*S**3, shape, scaled(dims), scaled(com))
    # Low mounting flange is part of the pedestal, on the same contact plane.
    flange = put(pedestal,'collision',name='foot')
    put(flange,'pose',fmt((0,0,.003,0,0,0)))
    solid(flange,'cylinder',(.050,.006))
    # Split the pedestal mass between the flange and column. Parallel-axis rule.
    stem = pedestal.find('collision')
    stem.find('pose').text = fmt((0,0,.07675,0,0,0))
    stem.find('geometry/cylinder/length').text = '.1415'
    pieces = [(.035, .050, .006, .003), (.090,.02025,.1415,.07675)]
    z = sum(mass*c for mass,_,_,c in pieces) / .125
    iner = pedestal.find('inertial')
    iner.find('pose').text = fmt((0,0,z,0,0,0))
    ix = sum(mass*((3*r*r+h*h)/12 + (c-z)**2) for mass,r,h,c in pieces)
    iz = sum(mass*r*r/2 for mass,r,_,_ in pieces)
    for axis, value in zip(('ixx','iyy','izz'),(ix,ix,iz)):
        iner.find('inertia/'+axis).text = f'{value:.12g}'


def origin(src, dst):
    pose = src.findtext('pose','0 0 0 0 0 0').split()
    put(dst,'origin',xyz=' '.join(pose[:3]),rpy=' '.join(pose[3:]))


def urdf(m):
    robot = ET.Element('robot',name=m.get('name'))
    # KDL does not support inertia on the root. This is a coordinate frame only.
    put(robot,'link',name='base_frame')
    j = put(robot,'joint',name='base_frame_joint',type='fixed')
    put(j,'parent',link='base_frame')
    put(j,'child',link='base_link')
    for link in m.findall('link'):
        dest = put(robot,'link',name=link.get('name'))
        src = link.find('inertial')
        iner = put(dest,'inertial')
        origin(src,iner)
        put(iner,'mass',value=src.findtext('mass'))
        put(iner,'inertia',**{e.tag:e.text for e in src.find('inertia')})
        for item in link.findall('visual')+link.findall('collision'):
            out = put(dest,item.tag,name=item.get('name'))
            origin(item,out)
            geo = put(out,'geometry')
            shape = item.find('geometry')[0]
            vals = {e.tag:e.text for e in shape}
            if shape.tag == 'mesh':
                vals['filename'] = vals.pop('uri').replace(
                    'model://wildthumper/', 'package://basic_robot/models/wildthumper/'
                ).replace('model://basic_robot/', 'package://basic_robot/')
            put(geo,shape.tag,**vals)
            if item.tag == 'visual':
                mat = put(out,'material',name='color_'+item.get('name'))
                put(mat,'color',rgba=item.findtext('material/diffuse'))
    for src in m.findall('joint'):
        kind = 'continuous' if '_wheel_joint' in src.get('name') else src.get('type')
        dst = put(robot,'joint',name=src.get('name'),type=kind)
        origin(src,dst)
        for role in ('parent','child'):
            put(dst,role,link=src.findtext(role))
        if kind != 'fixed':
            put(dst,'axis',xyz=src.findtext('axis/xyz'))
            put(dst,'limit',**{e.tag:e.text for e in src.find('axis/limit')
                               if kind != 'continuous' or e.tag in ('velocity','effort')})
            put(dst,'dynamics',damping=src.findtext('axis/dynamics/damping'))
    return robot


def generate():
    sdf = ET.parse(ROOT/'models/wildthumper/model.sdf').getroot()
    model = sdf.find('model')
    model.set('name','wild_puma')
    platform(model)
    arm(model)
    states = model.find("plugin[@name='gz::sim::systems::JointStatePublisher']")
    states.find('topic').text = '/joint_states'
    for joint in model.findall('joint'):
        if joint.get('type') != 'fixed':
            put(states,'joint_name',joint.get('name'))
    return {'models/wild_puma/model.sdf':sdf, 'urdf/wild_puma.urdf':urdf(model)}


def render(root):
    ET.indent(root, space='  ')
    return ET.tostring(root, encoding='unicode',xml_declaration=True)+'\n'


if __name__ == '__main__':
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument('--check',action='store_true')
    check = args.parse_args().check
    for filename, tree in generate().items():
        path = ROOT/filename
        if check:
            if path.read_text() != render(tree):
                raise SystemExit(f'Stale file: {filename}')
        else:
            path.parent.mkdir(parents=True,exist_ok=True)
            path.write_text(render(tree))
