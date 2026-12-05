#!/usr/bin/env python3
"""Check the legacy cassette feeders against the conceptual barn geometry."""

import argparse
import numpy as np

from check_feeder_access import (
    Robot, Scene, Solid, barn_solids, description_directory, feeder_geometry, load_xacro,
)


def placed(robot, pose, geometry):
    transforms = robot.poses(pose)
    return tuple(Solid(s.owner, s.name, transforms[s.owner] @ s.pose, s.half_size) for s in geometry)


def check_tier(robot, tier, side_sign, opening, moving, scene, trim):
    minimum_xy, maximum_xy, rim_z, _ = opening
    target_y = (minimum_xy[1] + maximum_xy[1]) / 2
    if tier == 'lower':
        # The lower mouth is recessed. Drop near its aisle-side edge to keep
        # the top of the narrow cassette under the descending waste board.
        target_y = minimum_xy[1] + 0.053 if side_sign > 0 else maximum_xy[1] - 0.053
    else:
        target_y -= side_sign * 0.025
    joints = {motion: f'{tier}_{motion}_joint' for motion in ('reach', 'height', 'gate')}
    reach = (side_sign * (target_y - robot.origin[1]) - 0.12) / 3
    if not 0 <= reach <= robot.limits(joints['reach'])[1]:
        raise ValueError(f'{tier} target requires {reach * 3:.3f} m of Y travel')
    gate = robot.limits(joints['gate'])[1]
    stage = 0.150 / 3
    steps = (
        (np.linspace(0, stage, 13), 0, 0),
        ([stage], np.linspace(0, trim, 7), 0),
        (np.linspace(stage, reach, 32), trim, 0),
        ([reach], trim, np.linspace(0, gate, 10)),
    )
    closest = (float('inf'), '')
    for reach_steps, height_steps, gate_steps in steps:
        for r, z, g in zip(*np.broadcast_arrays(reach_steps, height_steps, gate_steps)):
            pose = {joints['reach']: float(r), joints['height']: float(z), joints['gate']: float(g)}
            closest = min(closest, *(scene.closest(s) for s in placed(robot, pose, moving)))
    final = {joints['reach']: reach, joints['height']: trim, joints['gate']: gate}
    drop = robot.poses(final)[f'{tier}_drop'][:3, 3]
    cassette_door = next(s for s in moving if s.owner == f'{tier}_gate' and s.name == 'horizontal_door')
    # Use the whole discharge rectangle, not only its centre. The door
    # overhangs the opening by 5 mm on each side.
    half_opening = cassette_door.half_size[:2] - np.array([0.0055, 0.005])
    edge = float(min(np.min(drop[:2] - half_opening - minimum_xy),
                     np.min(maximum_xy - drop[:2] - half_opening)))
    drop_height = float(drop[2] - rim_z)
    return closest, edge, drop_height


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--aisle-width', type=float, action='append')
    parser.add_argument('--lower-cassette', choices=('thin', 'full'), default='thin')
    parser.add_argument('--height-trim', type=float, default=0, help='Apply the same Z correction (m) to both tiers')
    args = parser.parse_args()
    widths = args.aisle_width or [0.8, 1.0, 1.2]
    if any(not 0.8 <= width <= 1.2 for width in widths):
        parser.error('aisle width must be 0.8–1.2 m')
    if not -0.06 <= args.height_trim <= 0.06:
        parser.error('height trim must be in the interval [-0.06, 0.06] m')

    directory = description_directory()
    source = directory / 'urdf/modular_feeder.urdf.xacro'
    passed = True
    for width in widths:
        barn = barn_solids(directory, width)
        scene = Scene(s for s in barn if s.name != 'concrete_collision'
                      and s.bounds[0][0] < 0.8 and s.bounds[1][0] > -0.8)
        for side, sign in (('left', 1), ('right', -1)):
            urdf = load_xacro(source, {'layout': 'legacy', 'feed_side': side,
                                       'lower_cassette': args.lower_cassette})
            # Feed on one side at a time, with 0.12 m between the 560 mm
            # chassis edge and the serviced side's nominal aisle edge.
            robot = Robot(urdf, 'base_link', (0, sign * (width - 0.8) / 2, 0))
            parked = min(scene.closest(s) for s in placed(robot, {}, robot.geometry))
            passed &= parked[0] >= 0
            print(f'{width:.1f} m {side:5s} parked: {parked[0]*1000:6.1f} mm  {parked[1]}')
            for tier in ('lower', 'upper'):
                moving = [s for s in robot.geometry if s.owner.startswith(f'{tier}_')
                          and not s.owner.endswith('_mount')]
                opening = feeder_geometry(barn, side, tier)
                (gap, pair), edge, drop_height = check_tier(
                    robot, tier, sign, opening, moving, scene, args.height_trim,
                )
                passed &= min(gap, edge, drop_height) >= 0
                print(f'{width:.1f} m {side:5s} {tier}: clearance {gap*1000:6.1f} mm, '
                      f'opening edge {edge*1000:5.1f} mm, drop {drop_height*1000:5.1f} mm  {pair}')
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
