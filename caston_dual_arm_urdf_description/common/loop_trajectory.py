"""Shared, degree-screened IK keyframes for simulator-only loop tests."""
import math
from functools import lru_cache

from wrist_kinematics import solve_wrist


@lru_cache(maxsize=8)
def wrist_keyframe(side, pitch, roll):
    result = solve_wrist(side, pitch, roll)
    if not result.get('screening_pass'):
        raise ValueError(f'Unscreened wrist keyframe: {side}, {pitch}, {roll}')
    return result['motor_deg']


def target_angles(t):
    """17 s: neutral, pitch 10°, roll ±5°, combined, gripper ±30°, neutral.

    Interpolation is in motor space; only the IK keyframes are CAD-screened.
    """
    phase = int(max(0, t-1)//4)
    u = min(1., max(0., (t-1-phase*4)/4))
    envelope = math.sin(math.pi*u)**2 if t >= 1 else 0.
    pitch = 10 if phase in (0, 2) else 0
    roll = 5 if phase in (1, 2) else 0
    grip = 30*envelope if phase == 3 else 0.
    targets = {}
    for side in ('left', 'right'):
        motors = wrist_keyframe(side, pitch, roll if side == 'left' else -roll)
        for suffix in ('a', 'b'):
            targets[f'{side}_crank_{suffix}_joint'] = math.radians(motors[suffix])*envelope
        targets[f'{side}_gripper_horn_joint'] = math.radians(grip if side == 'left' else -grip)
    return targets

