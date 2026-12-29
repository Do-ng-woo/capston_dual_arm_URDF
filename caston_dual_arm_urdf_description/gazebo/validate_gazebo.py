"""Measure actual Gazebo/DART closure residuals under motor torque control.

Run with /usr/bin/python3 (Ubuntu's Gazebo Python bindings).
"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import time

# Import math bindings before sim: Link.world_pose returns this pybind type.
from gz.math7 import Vector3d
from gz import sim8 as sim

from build_gazebo import OUTPUT, STEP, build, gains
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "common"))

from loop_trajectory import target_angles


def validate(seconds=17, gravity=0., open_loops=False, tolerance_mm=0.5):
    os.environ.setdefault('GZ_PARTITION', f'caston_validation_{os.getpid()}')
    path, metadata = build(gravity=gravity, open_loops=open_loops)
    fixture = sim.TestFixture(str(path))
    state = dict(joints={}, links={}, targets={}, failure=None)
    max_errors = {c['name']: 0. for c in metadata['closures']}
    joint_ranges = {}
    peak_motor_error = 0.
    rows = []
    selected = metadata['motors'] + [f'{side}_{part}_joint' for side in ('left', 'right')
                                    for part in ('wrist_pitch', 'wrist_roll', 'outer_rocker', 'inner_rocker', 'outer_follower', 'inner_follower')]

    def pre(info, ecm):
        try:
            if not state['joints']:
                world = sim.World(sim.world_entity(ecm))
                model = sim.Model(world.model_by_name(ecm, metadata['model']))
                for name in selected:
                    joint = sim.Joint(model.joint_by_name(ecm, name))
                    if not joint.valid(ecm):
                        raise RuntimeError(f'Missing joint {name}')
                    joint.enable_position_check(ecm)
                    joint.enable_velocity_check(ecm)
                    state['joints'][name] = joint
                    joint_ranges[name] = [math.inf, -math.inf]
                for c in metadata['closures']:
                    for name in (c['a'], c['b']):
                        state['links'][name] = sim.Link(model.link_by_name(ecm, name))
                print(f'Gazebo fixture: {model.link_count(ecm)} links, {len(metadata["closures"])} closures; gravity={gravity}', flush=True)
            t = info.iterations*STEP
            # IK targets are updated at 100 Hz; physics still advances at 1 kHz.
            if not state['targets'] or info.iterations % 10 == 0:
                state['targets'] = target_angles(t)
            for name in metadata['motors']:
                joint = state['joints'][name]
                q, v = joint.position(ecm), joint.velocity(ecm)
                if not q or not v:
                    continue
                p, d, maximum = gains(name)
                effort = p*(state['targets'][name]-q[0])-d*v[0]
                joint.set_force(ecm, [max(-maximum, min(maximum, effort))])
        except Exception as error:
            state['failure'] = str(error)

    def post(info, ecm):
        nonlocal peak_motor_error
        if state['failure'] or info.iterations % 10:
            return
        try:
            t = info.iterations*STEP
            errors = {}
            for c in metadata['closures']:
                pa = state['links'][c['a']].world_pose(ecm)
                pb = state['links'][c['b']].world_pose(ecm)
                a = pa.pos()+pa.rot().rotate_vector(Vector3d(*c['local_a']))
                b = pb.pos()+pb.rot().rotate_vector(Vector3d(*c['local_b']))
                error = (a-b).length()
                if not math.isfinite(error):
                    raise RuntimeError(f'Nonfinite closure: {c["name"]}')
                errors[c['name']] = error*1000
                max_errors[c['name']] = max(max_errors[c['name']], error*1000)
            angles = {}
            for name, joint in state['joints'].items():
                values = joint.position(ecm)
                if not values:
                    raise RuntimeError(f'Joint position unavailable: {name}')
                q = values[0]
                if not math.isfinite(q):
                    raise RuntimeError(f'Nonfinite joint: {name}')
                angles[name+'_deg'] = math.degrees(q)
                joint_ranges[name][0] = min(joint_ranges[name][0], math.degrees(q))
                joint_ranges[name][1] = max(joint_ranges[name][1], math.degrees(q))
                if name in state['targets']:
                    peak_motor_error = max(peak_motor_error, abs(math.degrees(state['targets'][name]-q)))
            rows.append(dict(time_s=t, **errors, **angles))
            if info.iterations % 4000 == 0:
                print(f't={t:.1f}s, max closure error={max(errors.values()):.6f} mm', flush=True)
        except Exception as error:
            state['failure'] = str(error)

    fixture.on_pre_update(pre)
    fixture.on_post_update(post)
    fixture.finalize()
    started = time.monotonic()
    completed = fixture.server().run(True, round(seconds/STEP), False)
    maximum = max(max_errors.values())
    moved = {name: hi-lo for name, (lo, hi) in joint_ranges.items()}
    # A stationary assembled model is insufficient evidence of working loops.
    expected_motion = seconds >= 17
    motion_ok = all(moved[name] > (5 if '_gripper_' in name else 0.5) for name in selected) if expected_motion else None
    report = dict(passed=bool(completed and not state['failure'] and rows and maximum <= tolerance_mm and (motion_ok is not False)),
                  completed=completed, failure=state['failure'], simulation_seconds=seconds, wall_seconds=time.monotonic()-started,
                  gravity_z=gravity, open_loop_negative_control=open_loops, solver='DART PGS', timestep_s=STEP,
                  tolerance_mm=tolerance_mm, max_closure_error_mm=maximum, per_closure_max_mm=max_errors,
                  joint_ranges_deg=joint_ranges, motor_motion_ok=motion_ok, peak_motor_tracking_error_deg=peak_motor_error,
                  fixture=metadata, limitations=['No collisions', 'Non-wrist/gripper joints locked', '12 virtual links add 0.012 kg',
                                               'Spherical joints do not model PHS5 tilt stops', 'Residual sampled every 10 physics steps',
                                               'Limited trajectory; does not validate full workspace or hardware limits'])
    suffix = 'open_loop' if open_loops else ('gravity' if gravity else 'zero_gravity')
    destination = OUTPUT / f'validation_{suffix}.json'
    destination.write_text(json.dumps(report, indent=2)+'\n')
    if rows:
        with (OUTPUT / f'validation_{suffix}.csv').open('w') as file:
            writer = csv.DictWriter(file, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    print(json.dumps({k: report[k] for k in ('passed', 'failure', 'simulation_seconds', 'wall_seconds', 'max_closure_error_mm', 'motor_motion_ok', 'peak_motor_tracking_error_deg')}, indent=2), flush=True)
    print(destination, flush=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=17)
    parser.add_argument('--gravity', type=float, default=0.)
    parser.add_argument('--open-loops', action='store_true', help='Negative control: omit all closure welds')
    parser.add_argument('--tolerance-mm', type=float, default=0.5)
    args = parser.parse_args()
    if args.seconds <= 0 or args.tolerance_mm <= 0:
        parser.error('seconds and tolerance must be positive')
    result = validate(args.seconds, args.gravity, args.open_loops, args.tolerance_mm)
    raise SystemExit(0 if result['passed'] else 1)
