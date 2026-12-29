"""Interactive MuJoCo closed-loop wrist/gripper demonstration.

Space pauses/resumes. Close the window to stop. The 17 s motion repeats after
a 2 s neutral hold. Default: fixed arms/base, zero gravity, no contacts.
"""
import argparse
import json
import time

import mujoco
import mujoco.viewer
import numpy as np

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "common"))

from loop_trajectory import target_angles
from validate_mujoco import OUTPUT, closure_errors, control, load_fixture


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gravity', type=float, default=0.)
    parser.add_argument('--contacts', action='store_true')
    parser.add_argument('--once', action='store_true', help='Run one cycle, then hold neutral with the viewer still open')
    args = parser.parse_args()
    model, data, path, _ = load_fixture(args.gravity, args.contacts)
    # Warm the screened IK keyframe cache before the real-time animation.
    for t in (0, 3, 7, 11):
        target_angles(t)
    paused = False

    def key_callback(key):
        nonlocal paused
        if key == 32:
            paused = not paused

    print(f'MuJoCo {mujoco.__version__}: {path}', flush=True)
    print('Repeating wrist/gripper demo. Space: pause/resume; close window: exit.', flush=True)
    dt = float(model.opt.timestep)
    with mujoco.viewer.launch_passive(model, data, key_callback=key_callback, show_left_ui=False, show_right_ui=False) as viewer:
        with viewer.lock():
            viewer.cam.lookat[:] = (0.0, 0.1, 0.15)
            viewer.cam.distance = 1.8
            viewer.cam.azimuth = 90
            viewer.cam.elevation = -10
            viewer.opt.geomgroup[3] = 0  # Voxel collision proxies stay physical.
            viewer.opt.sitegroup[:] = 0
        next_frame = time.monotonic()
        next_report = 0.
        frame = 0
        while viewer.is_running():
            if not paused:
                steps = round((frame+1)/60/dt)-round(frame/60/dt)
                for _ in range(steps):
                    t = min(float(data.time), 17.) if args.once else float(data.time) % 19
                    control(model, data, target_angles(t))
                    mujoco.mj_step(model, data)
                    if not np.isfinite(data.qpos).all() or any(data.warning.number):
                        raise RuntimeError(f'MuJoCo runtime warning: {data.warning.number}')
                frame += 1
                if data.time >= next_report:
                    mujoco.mj_forward(model, data)
                    errors = closure_errors(model, data)
                    report = dict(simulation_time=float(data.time), paused=paused,
                                  gravity_z=args.gravity, contacts_enabled=args.contacts,
                                  max_closure_error_mm=max(errors.values()), per_closure_mm=errors,
                                  joint_angles_deg={name: float(np.degrees(data.qpos[model.joint(name).qposadr[0]]))
                                                    for name in target_angles(0)}, contacts=int(data.ncon))
                    (OUTPUT / 'gui_runtime.json').write_text(json.dumps(report, indent=2)+'\n')
                    next_report = float(data.time)+1
            viewer.sync()
            next_frame += 1/60
            remaining = next_frame-time.monotonic()
            if remaining > 0:
                time.sleep(remaining)
            elif remaining < -0.2:
                next_frame = time.monotonic()


if __name__ == '__main__':
    main()
