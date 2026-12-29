"""Run torque-driven wrist/gripper loop checks in MuJoCo, without ROS."""
import argparse
import csv
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "common"))

from model_data import gains
from loop_trajectory import target_angles

PACKAGE = Path(__file__).resolve().parent
SOURCE = PACKAGE / 'caston_dual_arm_mujoco.xml'
OUTPUT = PACKAGE
PASSIVE_PARTS = ('wrist_pitch', 'wrist_roll', 'outer_rocker', 'inner_rocker', 'outer_follower', 'inner_follower')


def load_fixture(gravity=0., contacts=False, open_loops=False):
    root = ET.parse(SOURCE).getroot()
    root.find('compiler').set('meshdir', str(PACKAGE.parent / 'meshes'))
    root.find('option').set('gravity', f'0 0 {gravity}')
    locked = []
    for body in root.findall('.//body'):
        for joint in list(body.findall('joint')):
            name = joint.get('name')
            active = any(t in name for t in ('_wrist_roll_', '_wrist_pitch_', '_crank_', '_rod_', '_gripper_', '_outer_', '_inner_'))
            if active:
                joint.set('damping', '0.002')
            else:
                locked.append(name)
                body.remove(joint)
    for motor in list(root.find('actuator')):
        if motor.get('joint') in locked:
            root.find('actuator').remove(motor)
        else:
            limit = gains(motor.get('joint'))[2]
            motor.set('ctrllimited', 'true')
            motor.set('ctrlrange', f'{-limit} {limit}')
    # Keep collision proxies in the fixture, so --contacts changes only a flag.
    flag = root.find('option/flag')
    if flag is None:
        flag = ET.SubElement(root.find('option'), 'flag')
    flag.set('contact', 'enable' if contacts else 'disable')
    # Do not silently reset an unstable simulation.
    flag.set('autoreset', 'disable')
    if open_loops:
        for equality in root.find('equality'):
            equality.set('active', 'false')
    OUTPUT.mkdir(exist_ok=True)
    suffix = ('gravity' if gravity else 'zero_gravity') + ('_contacts' if contacts else '') + ('_open_loop' if open_loops else '')
    path = OUTPUT / f'fixture_{suffix}.xml'
    ET.indent(root, space='  ')
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data, path, locked


def control(model, data, targets):
    """Apply the same bounded PD motor torques used in the Gazebo fixture."""
    for name, target in targets.items():
        joint = model.joint(name)
        q = data.qpos[joint.qposadr[0]]
        v = data.qvel[joint.dofadr[0]]
        p, d, maximum = gains(name)
        motor = model.actuator(name.removesuffix('_joint')+'_motor')
        data.ctrl[motor.id] = np.clip(p*(target-q)-d*v, -maximum, maximum)


def closure_errors(model, data):
    errors = {}
    for i in range(model.neq):
        name = model.equality(i).name
        a = data.site(name+'_a').xpos
        b = data.site(name+'_b').xpos
        errors[name] = float(np.linalg.norm(a-b)*1000)
    return errors


def validate(seconds=17., gravity=0., contacts=False, open_loops=False, tolerance_mm=0.5):
    started = time.monotonic()
    # Compile the original full model as well; the dynamic fixture locks arms.
    original = mujoco.MjModel.from_xml_path(str(SOURCE))
    model, data, path, locked = load_fixture(gravity, contacts, open_loops)
    motors = list(target_angles(0))
    selected = motors + [f'{side}_{part}_joint' for side in ('left', 'right') for part in PASSIVE_PARTS]
    joint_ranges = {name: [math.inf, -math.inf] for name in selected}
    max_errors = closure_errors(model, data)
    initial_max = max(max_errors.values())
    max_tracking = 0.
    max_contacts = data.ncon
    max_penetration = 0.
    rows = []
    failure = None
    step = float(model.opt.timestep)
    iterations = round(seconds/step)
    targets = target_angles(0)
    print(f'MuJoCo {mujoco.__version__}: original {original.nbody-1} bodies, {original.njnt} joints, {original.nu} motors, {original.neq} closures, {original.ngeom} geoms', flush=True)
    print(f'Fixture: {len(locked)} joints locked; gravity={gravity}; contacts={contacts}; open_loops={open_loops}', flush=True)
    try:
        for i in range(iterations):
            if i % 10 == 0:
                targets = target_angles(data.time)
            control(model, data, targets)
            mujoco.mj_step(model, data)
            if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
                raise RuntimeError('Nonfinite simulation state')
            if any(data.warning.number):
                raise RuntimeError('MuJoCo runtime warning: '+str(data.warning.number))
            max_contacts = max(max_contacts, data.ncon)
            if data.ncon:
                max_penetration = max(max_penetration, float(-min(data.contact.dist[:data.ncon]))*1000)
            if (i+1) % 10:
                continue
            # mj_step's cached Cartesian positions precede the integration.
            # Forward before measuring sites against the current qpos.
            mujoco.mj_forward(model, data)
            errors = closure_errors(model, data)
            if not all(math.isfinite(value) for value in errors.values()):
                raise RuntimeError('Nonfinite closure residual')
            for name, value in errors.items():
                max_errors[name] = max(max_errors[name], value)
            angles = {}
            for name in selected:
                q = float(data.qpos[model.joint(name).qposadr[0]])
                deg = math.degrees(q)
                angles[name+'_deg'] = deg
                joint_ranges[name][0] = min(joint_ranges[name][0], deg)
                joint_ranges[name][1] = max(joint_ranges[name][1], deg)
                if name in targets:
                    max_tracking = max(max_tracking, abs(math.degrees(targets[name]-q)))
            rows.append(dict(time_s=float(data.time), contacts=int(data.ncon), **errors, **angles))
            if (i+1) % 4000 == 0:
                print(f't={data.time:.1f}s, max closure error={max(errors.values()):.6f} mm, contacts={data.ncon}', flush=True)
    except Exception as error:
        failure = str(error)
    motion_ok = all(hi-lo > (5 if '_gripper_' in name else 0.5) for name, (lo, hi) in joint_ranges.items()) if seconds >= 17 else None
    maximum = max(max_errors.values())
    passed = bool(failure is None and rows and maximum <= tolerance_mm and motion_ok is not False)
    report = dict(passed=passed, failure=failure, mujoco_version=mujoco.__version__, simulation_seconds=float(data.time),
                  requested_seconds=seconds, wall_seconds=time.monotonic()-started, gravity_z=gravity,
                  contacts_enabled=contacts, open_loop_negative_control=open_loops, timestep_s=step,
                  initial_max_closure_error_mm=initial_max, max_closure_error_mm=maximum, tolerance_mm=tolerance_mm,
                  per_closure_max_mm=max_errors, joint_ranges_deg=joint_ranges, motor_motion_ok=motion_ok,
                  peak_motor_tracking_error_deg=max_tracking, max_contacts=int(max_contacts), max_penetration_mm=max_penetration,
                  runtime_warning_counts=data.warning.number.tolist(), locked_joints=locked,
                  original_model=dict(bodies=original.nbody-1, joints=original.njnt, motors=original.nu,
                                      loop_constraints=original.neq, geoms=original.ngeom),
                  fixture=str(path), limitations=['Base fixed; other arm and wheel joints locked',
                                                'Damping set to 0.002 for Gazebo fixture comparison',
                                                'Contact geometry is the existing voxel proxy approximation',
                                                'PHS5 tilt stops, rod twist and TPU deformation not modeled',
                                                '17-second limited trajectory; residuals sampled every 10 ms',
                                                'Loop residual pass does not certify tracking or collision clearance'])
    suffix = path.stem.removeprefix('fixture_')
    destination = OUTPUT / f'validation_{suffix}.json'
    destination.write_text(json.dumps(report, indent=2)+'\n')
    if rows:
        with (OUTPUT / f'validation_{suffix}.csv').open('w') as file:
            writer = csv.DictWriter(file, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    print(json.dumps({k: report[k] for k in ('passed', 'failure', 'simulation_seconds', 'wall_seconds', 'max_closure_error_mm', 'motor_motion_ok', 'peak_motor_tracking_error_deg', 'max_contacts', 'max_penetration_mm')}, indent=2), flush=True)
    print(destination, flush=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=17.)
    parser.add_argument('--gravity', type=float, default=0.)
    parser.add_argument('--contacts', action='store_true')
    parser.add_argument('--open-loops', action='store_true')
    parser.add_argument('--tolerance-mm', type=float, default=0.5)
    args = parser.parse_args()
    if args.seconds <= 0 or args.tolerance_mm <= 0:
        parser.error('seconds and tolerance must be positive')
    result = validate(args.seconds, args.gravity, args.contacts, args.open_loops, args.tolerance_mm)
    raise SystemExit(0 if result['passed'] else 1)
