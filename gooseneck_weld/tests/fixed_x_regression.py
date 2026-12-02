#!/usr/bin/env python3
"""Offline XYZ/axis audit. Only SDK CLI processes; never creates a ROS graph."""
import argparse
import json
import math
from pathlib import Path
import subprocess

import numpy as np

from regression import DATA, SDK, axes, quaternion, run


def independently_fit_intersection(result):
    # Native result PLY: packed XYZ float32 + RGB uint8. Fit the displayed
    # GREEN and YELLOW faces independently, not from the SDK's CSV normals.
    with result.open('rb') as stream:
        while True:
            line = stream.readline()
            if line.strip() == b'end_header':
                break
            if not line or stream.tell() > 4096:
                raise AssertionError('unexpected native PLY header')
        cloud = np.fromfile(stream, dtype=[('xyz', '<f4', (3,)), ('rgb', 'u1', (3,))])
    normals = []
    for color in ((55, 195, 115), (245, 205, 55)):
        points = cloud['xyz'][np.all(cloud['rgb'] == color, axis=1)].astype(float)
        assert len(points) > 100
        points = points[::max(1, len(points)//5000)]
        for _ in range(3):
            center = np.mean(points, axis=0)
            _, vectors = np.linalg.eigh((points-center).T @ (points-center))
            normal = vectors[:, 0]
            residual = abs((points-center) @ normal)
            points = points[residual <= max(0.35, np.quantile(residual, 0.85))]
        normals.append(normal)
    reference = np.cross(*normals)
    reference /= np.linalg.norm(reference)
    return reference * (1 if reference[0] >= 0 else -1)


def check_fixed(cloud, output, prefix, slot=1):
    common = (f'gooseneck.groove_index={slot}',)
    before = run(cloud, output, prefix+'_joint_before', *common,
                 'gooseneck.orientation_mode=joint_bisector')
    legacy = run(cloud, output, prefix+'_shared_before', *common)
    fixed = run(cloud, output, prefix+'_fixed_x', *common,
                'gooseneck.orientation_mode=fixed_workpiece_x')
    reference = np.array([float(fixed[0]['reference_intersection_'+k]) for k in 'xyz'])
    observed = independently_fit_intersection(output / (prefix+'_fixed_x_result.ply'))
    fit_angle = math.degrees(math.atan2(np.linalg.norm(np.cross(reference, observed)), reference @ observed))
    assert fit_angle < 3, (cloud, 'green/yellow plane mismatch', fit_angle)
    rotations = []
    for old, shared, row in zip(before, legacy, fixed):
        np.testing.assert_allclose([float(old[k]) for k in 'xyz'],
                                   [float(row[k]) for k in 'xyz'], atol=1e-9)
        np.testing.assert_allclose([float(shared[k]) for k in 'xyz'],
                                   [float(row[k]) for k in 'xyz'], atol=1e-9)
        matrix = axes(row)
        rotations.append(matrix)
        np.testing.assert_allclose(matrix[:, 0], reference, atol=1e-9)
        np.testing.assert_allclose(matrix[:, 2],
            [-float(row['world_torch_body_axis_'+k]) for k in 'xyz'], atol=1e-9)
        assert float(row['tool_x_intersection_error_deg']) < 1e-7
        assert row['pose_source'] == 'fixed_base_front_intersection'
        assert row['tool_x_reference'] == 'base_front_intersection'
    for left, right in zip(fixed, fixed[1:]):
        assert quaternion(left) @ quaternion(right) >= 0
    turns = [math.degrees(2*math.acos(min(1, abs(quaternion(a)@quaternion(b)))))
             for a,b in zip(before, before[1:])]
    audit = {'cloud': str(cloud), 'slot': slot, 'path_count': len(fixed),
             'xyz_unchanged': True, 'fixed_x': reference.tolist(),
             'independent_green_yellow_fit_error_deg': fit_angle,
             'old_joint_max_adjacent_rotation_deg': max(turns)}
    print(f'PASS: {cloud.stem} slot{slot}: 8 identical X, unchanged XYZ, '
          f'independent green/yellow fit delta={fit_angle:.3f}deg')
    return audit


def check_signs_and_offsets(cloud, out):
    fixed = run(cloud, out, 'sign_base', 'gooseneck.orientation_mode=fixed_workpiece_x')
    flip_x = run(cloud, out, 'sign_reverse_x', 'gooseneck.orientation_mode=fixed_workpiece_x',
                 'gooseneck.tool_x_positive=false')
    flip_z = run(cloud, out, 'sign_reverse_z', 'gooseneck.orientation_mode=fixed_workpiece_x',
                 'gooseneck.tool_z_to_body=true')
    roll = run(cloud, out, 'roll_offset', 'gooseneck.orientation_mode=fixed_workpiece_x',
               'gooseneck.corner_2.roll=25', 'gooseneck.body_tilt_deg=-12')
    for i, (a, x, z, r) in enumerate(zip(fixed, flip_x, flip_z, roll)):
        for candidate in (x,z):
            np.testing.assert_allclose([float(a[k]) for k in 'xyz'],
                                       [float(candidate[k]) for k in 'xyz'], atol=1e-9)
        np.testing.assert_allclose(axes(a)[:, 0], -axes(x)[:, 0], atol=1e-9)
        np.testing.assert_allclose(axes(a)[:, 2], axes(x)[:, 2], atol=1e-9)
        np.testing.assert_allclose(axes(a)[:, 0], axes(z)[:, 0], atol=1e-9)
        np.testing.assert_allclose(axes(a)[:, 2], -axes(z)[:, 2], atol=1e-9)
        np.testing.assert_allclose(axes(a)[:, 0], axes(r)[:, 0], atol=1e-9)
    for setting in ('gooseneck.side_lean_deg=1', 'gooseneck.safe_start.pitch=-45',
                    'gooseneck.safe_start.yaw=30', 'gooseneck.corner_4.pitch=1'):
        rejected = subprocess.run([str(SDK), str(cloud), str(out), 'invalid',
            '--set', 'gooseneck.orientation_mode=fixed_workpiece_x', '--set', setting],
            text=True, capture_output=True, timeout=30)
        assert rejected.returncode != 0 and '固定交线X' in rejected.stderr, rejected
    print('PASS: X/Z signs independent, physical body sign, roll/tilt keep X fixed; incompatible edits explained')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    cases = [('live_20261104_160336_814', 1), ('live_20261104_160300_749', 1),
             ('live_20261104_160017_391', 1), ('live_20261104_160017_391', 2),
             ('live_20261104_155850_206', 1), ('live_20261104_155850_206', 2)]
    if (DATA / 'live_20261202_215306_519.ply').is_file():
        cases.append(('live_20261202_215306_519', 1))
    audit = [check_fixed(DATA/(stem+'.ply'), args.output, stem+f'_slot{slot}', slot)
             for stem, slot in cases]
    check_signs_and_offsets(DATA/'live_20261104_160336_814.ply', args.output)
    (args.output/'axis_audit.json').write_text(json.dumps(audit, indent=2), encoding='utf-8')


if __name__ == '__main__':
    main()
