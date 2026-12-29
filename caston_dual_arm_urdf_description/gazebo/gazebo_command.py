"""Send wrist/gripper targets to the Gazebo-only closed_loop_gui.sdf fixture."""
import argparse
import math
import time

from gz.transport13 import Node
from gz.msgs10.double_pb2 import Double

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "common"))

from loop_trajectory import target_angles
from wrist_kinematics import solve_wrist


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--demo', action='store_true', help='17-second smooth motion sequence, ending at neutral')
    parser.add_argument('--side', choices=('left', 'right', 'both'), default='both')
    parser.add_argument('--pitch', type=float, default=0, help='Wrist pitch in degrees')
    parser.add_argument('--roll', type=float, default=0, help='Wrist roll in degrees, each side uses its own joint axis')
    parser.add_argument('--gripper', type=float, default=0, help='Opening motor angle magnitude in degrees (0 to 140)')
    args = parser.parse_args()
    if not 0 <= args.gripper <= 140:
        parser.error('--gripper must be between 0 and 140 degrees')
    sides = ('left', 'right') if args.side == 'both' else (args.side,)
    targets = {}
    for side in sides:
        result = solve_wrist(side, args.pitch, args.roll)
        if not result.get('screening_pass'):
            parser.error(f'Wrist target failed existing CAD/tilt screening: {side}: {result}')
        for suffix, degrees in result['motor_deg'].items():
            targets[f'{side}_crank_{suffix}_joint'] = math.radians(degrees)
        targets[f'{side}_gripper_horn_joint'] = math.radians(args.gripper)*(1 if side == 'left' else -1)
    node = Node()
    names = list(target_angles(0)) if args.demo else list(targets)
    publishers = {name: node.advertise(f'/caston/{name}/target', Double) for name in names}
    time.sleep(0.5)
    missing = [name for name, publisher in publishers.items() if not publisher.has_connections()]
    if missing:
        parser.error('Gazebo controller subscribers not found. Open closed_loop_gui.sdf in the same GZ_PARTITION first: '+', '.join(missing))
    print('Sending Gazebo simulation targets. The demo requires the simulation to be playing at real time.', flush=True)
    start = time.monotonic()
    duration = 17 if args.demo else 0.5
    try:
        while time.monotonic()-start < duration:
            values = target_angles(time.monotonic()-start) if args.demo else targets
            for name, value in values.items():
                publishers[name].publish(Double(data=value))
            time.sleep(0.02)
    finally:
        if args.demo:
            for _ in range(5):
                for publisher in publishers.values():
                    publisher.publish(Double(data=0.))
                time.sleep(0.02)
    print('Done.', flush=True)


if __name__ == '__main__':
    main()
