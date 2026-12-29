from pathlib import Path
import xml.etree.ElementTree as ET
import json

import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "common"))
from model_data import CLOSURES, LIMITS, PACKAGE, SOURCE, fmt, sub, xyz

OUTPUT = Path(__file__).resolve().parent / "caston_dual_arm_mujoco.xml"

def build():
    src = ET.parse(SOURCE).getroot()
    links = {link.get('name'): link for link in src.findall('link')}
    joints = {joint.find('child').get('link'): joint for joint in src.findall('joint')}
    origin = {name: tuple(-v for v in xyz(link.find('visual/origin').get('xyz'))) for name, link in links.items()}
    children = {name: [] for name in links}
    for name, joint in joints.items():
        children[joint.find('parent').get('link')].append(name)
    model = ET.Element('mujoco', model='caston_dual_arm')
    ET.SubElement(model, 'compiler', angle='degree', meshdir='../meshes', inertiafromgeom='false')
    ET.SubElement(model, 'option', timestep='0.001', integrator='implicitfast', gravity='0 0 -9.81', iterations='100')
    asset = ET.SubElement(model, 'asset')
    world = ET.SubElement(model, 'worldbody')
    equality = ET.SubElement(model, 'equality')
    actuator = ET.SubElement(model, 'actuator')
    contact = ET.SubElement(model, 'contact')
    collision_geometry = json.loads((PACKAGE / 'common' / 'collision_geometry.json').read_text(encoding='utf-8'))
    collision_policy = json.loads((PACKAGE / 'common' / 'collision_policy.json').read_text(encoding='utf-8'))
    for pair in collision_policy:
        ET.SubElement(contact, 'exclude', body1=pair['body1'], body2=pair['body2'])
    bodies = {}

    def add_body(name, parent, parent_origin):
        link = links[name]
        body = ET.SubElement(parent, 'body', name=name, pos=fmt(sub(origin[name], parent_origin)))
        bodies[name] = body
        inertia = link.find('inertial/inertia').attrib
        ET.SubElement(body, 'inertial', pos=link.find('inertial/origin').get('xyz'),
                      mass=link.find('inertial/mass').get('value'),
                      fullinertia=' '.join(inertia[key] for key in ('ixx','iyy','izz','ixy','ixz','iyz')))
        if name in joints:
            joint = joints[name]
            jname = joint.get('name')
            short = jname.removesuffix('_joint')
            attrs = dict(name=jname, damping='0.01')
            if short.endswith(('_rod_a','_rod_b')):
                attrs['type']='ball'
            else:
                attrs.update(type='hinge', axis=joint.find('axis').get('xyz'))
                if short in LIMITS:
                    attrs.update(limited='true', range=fmt(LIMITS[short]))
                elif '_crank_' in short:
                    attrs.update(limited='true', range='-75 75')
            ET.SubElement(body, 'joint', **attrs)
            if short.endswith(('_shoulder_pitch','_shoulder_roll','_shoulder_yaw','_elbow_pitch','_wrist_yaw','_crank_a','_crank_b','_gripper_horn')):
                motor = dict(name=short+'_motor',joint=jname)
                if '_crank_' in short:
                    motor.update(ctrllimited='true',ctrlrange='-3 3')
                ET.SubElement(actuator,'motor',**motor)
        mesh = Path(link.find('visual/geometry/mesh').get('filename')).name
        ET.SubElement(asset,'mesh',name=name,file=mesh,scale='0.001 0.001 0.001')
        # Keep the original mesh visual-only; collision shapes are authored separately.
        ET.SubElement(body, 'geom', name=name+'_visual', type='mesh', mesh=name,
                      pos=link.find('visual/origin').get('xyz'), contype='0', conaffinity='0', rgba='0.7 0.7 0.75 1')
        for i, shape in enumerate(collision_geometry[name]):
            attrs = dict(name=f'{name}_collision_{i}', pos=fmt(shape['pos']),
                         contype='1', conaffinity='1', group='3', rgba='0 0.6 0.9 0.15')
            if shape.get('type') == 'cylinder':
                attrs.update(type='cylinder', size=fmt((shape['radius'], shape['halfheight'])),
                             quat='0.707106781186548 0 0.707106781186548 0')
            else:
                attrs.update(type='box', size=fmt(v/2 for v in shape['size']))
            ET.SubElement(body, 'geom', **attrs)
        for child in children[name]:
            add_body(child,body,origin[name])

    add_body('base_link',world,(0,0,0))
    for side, closures in CLOSURES.items():
        for first, (second, point_mm) in closures.items():
            a, b = f'{side}_{first}_1', f'{side}_{second}_1'
            anchor = tuple(v/1000 for v in point_mm)
            name = f'{side}_{first}_closure'
            # Both sites coincide in the CAD zero pose.
            ET.SubElement(bodies[a],'site',name=name+'_a',pos=fmt(sub(anchor,origin[a])),size='0.001')
            ET.SubElement(bodies[b],'site',name=name+'_b',pos=fmt(sub(anchor,origin[b])),size='0.001')
            ET.SubElement(equality,'connect',name=name,site1=name+'_a',site2=name+'_b',
                          solref='0.005 1',solimp='0.95 0.99 0.001')
    ET.indent(model,space='  ')
    ET.ElementTree(model).write(OUTPUT,encoding='utf-8',xml_declaration=True)
    print(f'{OUTPUT}: {len(bodies)} bodies, {len(equality)} loop constraints')

if __name__ == '__main__':
    build()
