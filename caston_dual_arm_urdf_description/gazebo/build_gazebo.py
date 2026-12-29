"""Build a Gazebo Harmonic fixture from the URDF and CAD loop anchors.

The fixture isolates wrist/gripper dynamics: other joints are locked, the base
is welded to world, and contact is disabled. No source model is modified.
"""
import argparse
import json
import math
import re
from pathlib import Path
import xml.etree.ElementTree as ET

import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "common"))
from model_data import CLOSURES, LIMITS, PACKAGE, SOURCE, fmt, gains, sub, xyz

OUTPUT = Path(__file__).resolve().parent
MODEL_NAME = 'caston_loop_test'
WORLD_NAME = 'caston_loop_validation'
STEP = 0.001
VIRTUAL_MASS = 0.001


def add(parent, tag, text=None, **attrs):
    node = ET.SubElement(parent, tag, **attrs)
    if text is not None:
        node.text = str(text)
    return node


def is_motor(name):
    return '_crank_' in name or '_gripper_horn_' in name


def build(gravity=0.0, controllers=False, open_loops=False):
    source = ET.parse(SOURCE).getroot()
    links = {link.get('name'): link for link in source.findall('link')}
    origins = {'base_link': (0., 0., 0.)}
    pending = list(source.findall('joint'))
    while pending:
        ready = [j for j in pending if j.find('parent').get('link') in origins]
        if not ready:
            raise ValueError('URDF is not a connected tree')
        for joint in ready:
            origin = joint.find('origin')
            if xyz(origin.get('rpy', '0 0 0')) != (0., 0., 0.):
                raise ValueError('Rotated joint frames require explicit transforms')
            parent = origins[joint.find('parent').get('link')]
            origins[joint.find('child').get('link')] = tuple(a+b for a, b in zip(parent, xyz(origin.get('xyz'))))
            pending.remove(joint)

    sdf = ET.Element('sdf', version='1.10')
    world = add(sdf, 'world', name=WORLD_NAME)
    add(world, 'gravity', f'0 0 {gravity}')
    physics = add(world, 'physics', name='loop_validation', type='ignored')
    add(physics, 'max_step_size', STEP)
    add(physics, 'real_time_factor', 1 if controllers else 0)
    # DART's PGS solver handles redundant loop constraints more robustly.
    add(add(add(physics, 'dart'), 'solver'), 'solver_type', 'pgs')
    for filename, name in [('physics', 'Physics'), ('user-commands', 'UserCommands'), ('scene-broadcaster', 'SceneBroadcaster')]:
        plugin = add(world, 'plugin', filename=f'gz-sim-{filename}-system', name=f'gz::sim::systems::{name}')
        if name == 'Physics':
            add(plugin, 'engine', **{'filename': 'gz-physics-dartsim-plugin'})
    light = add(world, 'light', name='sun', type='directional')
    add(light, 'pose', '0 0 5 0 0 0')
    add(light, 'diffuse', '0.9 0.9 0.9 1')
    add(light, 'direction', '-0.3 -0.5 -1')
    model = add(world, 'model', name=MODEL_NAME)
    add(model, 'self_collide', 'false')
    for name, link in links.items():
        body = add(model, 'link', name=name)
        add(body, 'pose', fmt((*origins[name], 0, 0, 0)))
        inertial = add(body, 'inertial')
        inertial_src = link.find('inertial')
        o = inertial_src.find('origin')
        add(inertial, 'pose', o.get('xyz') + ' ' + o.get('rpy', '0 0 0'))
        add(inertial, 'mass', inertial_src.find('mass').get('value'))
        tensor = add(inertial, 'inertia')
        for key, value in inertial_src.find('inertia').attrib.items():
            add(tensor, key, value)
        visual = add(body, 'visual', name=name+'_visual')
        v = link.find('visual')
        add(visual, 'pose', v.find('origin').get('xyz')+' '+v.find('origin').get('rpy', '0 0 0'))
        mesh = add(add(visual, 'geometry'), 'mesh')
        source_mesh = v.find('geometry/mesh')
        mesh_path = PACKAGE / source_mesh.get('filename').split('description/', 1)[1]
        add(mesh, 'uri', mesh_path.as_uri())
        add(mesh, 'scale', source_mesh.get('scale', '1 1 1'))
        material = add(visual, 'material')
        add(material, 'ambient', '0.5 0.55 0.6 1')
        add(material, 'diffuse', '0.7 0.75 0.8 1')

    motors = []
    for joint in source.findall('joint'):
        name = joint.get('name')
        active = any(t in name for t in ('_wrist_roll_', '_wrist_pitch_', '_crank_', '_rod_', '_gripper_', '_outer_', '_inner_'))
        kind = 'ball' if '_rod_' in name else 'revolute'
        body = add(model, 'joint', name=name, type=kind if active else 'fixed')
        add(body, 'parent', joint.find('parent').get('link'))
        add(body, 'child', joint.find('child').get('link'))
        # SDF's default joint frame is the child link frame, at its origin.
        add(body, 'pose', '0 0 0 0 0 0', relative_to=joint.find('child').get('link'))
        if active and kind == 'revolute':
            axis = add(body, 'axis')
            add(axis, 'xyz', joint.find('axis').get('xyz'))
            short = name.removesuffix('_joint')
            limits = LIMITS.get(short, (-75, 75) if '_crank_' in name else (-360, 360))
            limit = add(axis, 'limit')
            add(limit, 'lower', math.radians(limits[0]))
            add(limit, 'upper', math.radians(limits[1]))
            add(limit, 'effort', gains(name)[2] if is_motor(name) else 100)
            add(add(axis, 'dynamics'), 'damping', 0.002)
        if is_motor(name):
            motors.append(name)
            if controllers:
                p, d, maximum = gains(name)
                plugin = add(model, 'plugin', filename='gz-sim-joint-position-controller-system', name='gz::sim::systems::JointPositionController')
                for key, value in [('joint_name', name), ('p_gain', p), ('i_gain', 0), ('d_gain', d), ('cmd_max', maximum), ('cmd_min', -maximum), ('initial_position', 0)]:
                    add(plugin, key, value)
                add(plugin, 'topic', f'/caston/{name}/target')

    weld = add(model, 'joint', name='base_to_world', type='fixed')
    add(weld, 'parent', 'world')
    add(weld, 'child', 'base_link')
    closures = []
    for side, definitions in CLOSURES.items():
        for first, (second, point_mm) in definitions.items():
            a, b = f'{side}_{first}_1', f'{side}_{second}_1'
            anchor = tuple(v/1000 for v in point_mm)
            name = f'{side}_{first}_closure'
            dummy = name+'_virtual_link'
            body = add(model, 'link', name=dummy)
            add(body, 'pose', fmt((*anchor, 0, 0, 0)))
            inertial = add(body, 'inertial')
            add(inertial, 'mass', VIRTUAL_MASS)
            inertia = add(inertial, 'inertia')
            for key in ('ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz'):
                add(inertia, key, 1e-8 if key in ('ixx', 'iyy', 'izz') else 0)
            joint = add(model, 'joint', name=name+'_ball', type='ball')
            add(joint, 'parent', a)
            add(joint, 'child', dummy)
            if not open_loops:
                plugin = add(model, 'plugin', filename='gz-sim-detachable-joint-system', name='gz::sim::systems::DetachableJoint')
                for key, value in [('parent_link', b), ('child_model', '__model__'), ('child_link', dummy), ('detach_topic', f'/caston/{name}/detach'), ('attach_topic', f'/caston/{name}/attach'), ('output_topic', f'/caston/{name}/state')]:
                    add(plugin, key, value)
            closures.append(dict(name=name, a=a, b=b, local_a=sub(anchor, origins[a]), local_b=sub(anchor, origins[b]), virtual_link=dummy))

    OUTPUT.mkdir(exist_ok=True)
    name = 'closed_loop_gui.sdf' if controllers else ('open_loop_control.sdf' if open_loops else 'closed_loop_validation.sdf')
    path = OUTPUT / name
    ET.indent(sdf, space='  ')
    ET.ElementTree(sdf).write(path, encoding='utf-8', xml_declaration=True)
    metadata = dict(world=WORLD_NAME, model=MODEL_NAME, timestep=STEP, gravity=gravity, closures=closures, motors=motors, added_virtual_mass_kg=VIRTUAL_MASS*len(closures), locked_other_joints=True, collisions=False)
    path.with_suffix('.json').write_text(json.dumps(metadata, indent=2)+'\n')
    if controllers:
        gui_template = Path('/usr/share/gz/gz-sim8/gui/gui.config')
        config = gui_template.read_text()
        config = re.sub(r'<camera_pose>.*?</camera_pose>', '<camera_pose>0.1047084 1.4906763 0.1300781 0 0.0868278 -1.6409233</camera_pose>', config, count=1)
        config = config.replace('<width>1000</width>', '<width>1400</width>', 1)
        config = config.replace('<height>845</height>', '<height>900</height>', 1)
        config = config.replace('name="quick_start" show_again="true"', 'name="quick_start" show_again="false"', 1)
        (OUTPUT / 'gui.config').write_text(config)
    print(path)
    return path, metadata


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gravity', type=float, default=0, help='Z gravity in m/s²; default 0 isolates loop dynamics')
    parser.add_argument('--gui', action='store_true', help='Include six Gazebo position controllers')
    args = parser.parse_args()
    build(args.gravity, args.gui)
