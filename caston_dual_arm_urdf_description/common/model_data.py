"""Shared CAD-derived wrist and gripper geometry and limits."""
from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[1]
SOURCE = PACKAGE / "urdf" / "caston_dual_arm_urdf.xacro"

# Degrees. CAD stopper contact minus approximately 2 degrees of clearance.
LIMITS = {
    'left_shoulder_pitch': (-108, 18),
    'right_shoulder_pitch': (-108, 18),
    'left_shoulder_roll': (-98, 8),
    'right_shoulder_roll': (-8, 98),
    'left_shoulder_yaw': (-98, 108),
    'right_shoulder_yaw': (-108, 98),
    'left_elbow_pitch': (-94, 0),
    'right_elbow_pitch': (-94, 0),
    'left_wrist_pitch': (-32, 40),
    'right_wrist_pitch': (-32, 40),
    'left_wrist_roll': (-19, 17),
    'right_wrist_roll': (-17, 19),
    'left_gripper_horn': (0, 140),
    'right_gripper_horn': (-140, 0),
}
# World-space CAD points in millimetres, see MODELING_NOTES.md.
CLOSURES = {
    'left': {
        'rod_a': ('wrist_pitch', (258.4026, 147.55738, 185.6549566)),
        'rod_b': ('wrist_pitch', (178.4026, 147.55738, 185.6549566)),
        'outer_follower': ('outer_finger', (242.4026, 102.06, 93.5215)),
        'inner_follower': ('inner_finger', (194.4026, 102.06, 93.5215)),
        'outer_coupler': ('outer_rocker', (261.3427, 99.5, 146.5182)),
        'inner_coupler': ('inner_rocker', (175.4832, 99.5, 146.6994)),
    },
    'right': {
        'rod_a': ('wrist_pitch', (-250.0974, 147.55738, 185.6549566)),
        'rod_b': ('wrist_pitch', (-170.0974, 147.55738, 185.6549566)),
        'outer_follower': ('outer_finger', (-234.0974, 102.06, 93.5215)),
        'inner_follower': ('inner_finger', (-186.0974, 102.06, 93.5215)),
        'outer_coupler': ('outer_rocker', (-253.0375, 99.5, 146.5182)),
        'inner_coupler': ('inner_rocker', (-167.178, 99.5, 146.6994)),
    },
}

def xyz(value):
    return tuple(map(float, value.split()))

def fmt(values):
    return ' '.join(f'{v:.15g}' for v in values)

def sub(a, b):
    return tuple(x-y for x, y in zip(a,b))


def gains(name):
    return (1.5, 0.05, 3.0) if '_crank_' in name else (0.3, 0.01, 0.5)
