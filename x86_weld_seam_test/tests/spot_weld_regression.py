#!/usr/bin/env python3
"""Offline SDK/CSV regression only. Never starts ROS, camera, ABB or welding."""
import argparse
import csv
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/cimc'))
from cimc.weld_algorithm import select_backend  # noqa: E402

CASES = ('capture_1790216105559', 'live_20260924_095031_427',
         'live_20260924_094336_444', 'live_20260924_092948_107',
         'live_20260924_091242_789', 'live_20260924_085227_114',
         'live_20260923_204704_730', 'live_20260923_165120_398',
         '20260616测试视野1', '20260616测试视野-2')
WAISTS = ('straight_left_waist', 'straight_right_waist')


def run(executable, cloud, out, name, settings, success=True):
    command = [str(executable), str(cloud), str(out), name]
    for key, value in settings.items():
        command += ['--set', f'{key}={value}']
    result = subprocess.run(command, capture_output=True, text=True, timeout=60)
    (out / f'{name}.log').write_text(result.stdout+'\n'+result.stderr, encoding='utf-8')
    if not success:
        assert result.returncode != 0, name
        assert not (out / f'{name}_features.csv').exists(), name
        return result.stderr
    assert result.returncode == 0, (name, result.stderr, result.stdout[-2000:])
    with (out / f'{name}_features.csv').open(newline='', encoding='utf-8') as stream:
        return list(csv.DictReader(stream))


def quaternion(row):
    return np.array([float(row[k]) for k in ('qw', 'qx', 'qy', 'qz')])


def verify(reference, spot, settings):
    expected = [row for row in reference if row['pose_group'] in WAISTS
                and row['feature_type'].endswith('_midpoint')]
    assert expected and len(spot) == len(expected)+2 <= 100
    assert spot[0]['feature_type'] == 'start_transition'
    assert spot[-1]['feature_type'] == 'end_transition'
    assert [row['weld_enabled'] for row in spot] == ['0']+['1']*len(expected)+['0']
    assert [row['order'] for row in spot] == [str(i) for i in range(len(spot))]
    for old, new in zip(expected, spot[1:-1]):
        for key in ('x', 'y', 'z', 'raw_x', 'raw_y', 'raw_z', 'pose_group',
                    'position_offset_group', 'feature_type', 'point_source',
                    'tool_positive_z_direction', 'tool_x_reference',
                    'tool_x_workpiece_direction'):
            assert old[key] == new[key], (key, old[key], new[key])
        a, b = quaternion(old), quaternion(new)
        np.testing.assert_allclose(abs(a @ b)/(np.linalg.norm(a)*np.linalg.norm(b)), 1, atol=1e-10)
    for left, right in zip(spot, spot[1:]):
        assert quaternion(left) @ quaternion(right) >= -1e-6
    for row in spot:
        assert abs(np.linalg.norm(quaternion(row))-1) < 2e-6
    for index, neighbor, group in ((0, 1, 'start_transition'), (-1, -2, 'end_transition')):
        delta = np.array([float(spot[index]['workpiece_'+k])-float(spot[neighbor]['workpiece_'+k])
                          for k in 'xyz'])
        expected_delta = np.array([0, float(settings.get('feature.safe_transition_offset_y', '20')),
                                  float(settings.get('feature.safe_transition_offset_z', '20'))])
        expected_delta += [float(settings.get(f'offset.{group}.{k}', '0')) for k in 'xyz']
        np.testing.assert_allclose(delta, expected_delta, atol=3e-5, rtol=0)
        assert spot[index]['pose_group'] == spot[neighbor]['pose_group']
    return len(expected)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--baseline-extractor', type=Path)
    parser.add_argument('--extractor', type=Path,
                        default=ROOT / 'x86_weld_seam_test/build/weld_seam_extractor')
    parser.add_argument('--yaml', type=Path,
                        default=ROOT / 'src/weld_seam_perception/config/weld_seam.yaml')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    params = yaml.safe_load(args.yaml.read_text())['weld_seam_node']['ros__parameters']
    overrides = dict(item.split('=', 1) for item in params['algorithm_overrides'])
    overrides.update({'pipeline.algorithm': 'corrugated', 'roi.enable': 'false',
                      'path.mode': 'rounded_features'})
    _, common = select_backend(overrides)
    report = []
    for stem in CASES:
        cloud = Path('/home/mini/scut_weld_data/pointclouds') / (stem+'.ply')
        reference = run(args.extractor, cloud, args.output, stem+'_rounded', common)
        if args.baseline_extractor:
            baseline = run(args.baseline_extractor, cloud, args.output, stem+'_before', common)
            assert baseline == reference, (stem, 'existing rounded mode changed')
        spot = run(args.extractor, cloud, args.output, stem+'_spot', dict(common, **{'path.mode': 'spot_weld'}))
        count = verify(reference, spot, common)
        report.append(dict(cloud=stem, spot_count=count, total_count=len(spot),
                           midpoint_xyz_and_orientation_unchanged=True,
                           old_rounded_unchanged=bool(args.baseline_extractor)))
        print(f'PASS: {stem}: {count} waist spot(s) + 2 safe points; exact reference XYZ/rotation')

    cloud = Path('/home/mini/scut_weld_data/pointclouds/live_20260924_095031_427.ply')
    spot_settings = dict(common, **{'path.mode': 'spot_weld', 'path.max_points': '4'})
    limited = run(args.extractor, cloud, args.output, 'limit_four', spot_settings)
    assert len(limited) == 4, 'internal rounded points must not consume spot point budget'
    message = run(args.extractor, cloud, args.output, 'limit_three_rejected',
                  dict(spot_settings, **{'path.max_points': '3'}), success=False)
    assert 'path.max_points' in message
    # A cropped ROI may contain only one diagonal, not a full four-corner cycle.
    # Unselected corner samples may be missing, but the actual spot must be real.
    single_settings = dict(spot_settings, **{'path.max_points': '3', 'roi.enable': 'true',
        'roi.min_x': '0', 'roi.max_x': '120', 'roi.min_y': '-inf', 'roi.max_y': 'inf',
        'roi.min_z': '-inf', 'roi.max_z': 'inf'})
    single = run(args.extractor, cloud, args.output, 'single_waist_roi', single_settings)
    assert len(single) == 3 and single[1]['pose_group'] in WAISTS
    assert single[1]['point_source'] == 'measured_red_seam_point'
    assert [row['weld_enabled'] for row in single] == ['0', '1', '0']
    print('PASS: one-waist ROI: one supported measured spot + 2 safety points')
    # Prove filtering does not change pose strategies or their compensation routing.
    for name, extra in (
        ('offsets', {'offset.straight_left_waist.x': '1.25', 'offset.start_transition.z': '2.5',
                     'offset.straight_right_waist.y': '-1.5', 'offset.end_transition.x': '0.75'}),
        ('legacy', {'path.rounded_pose_strategy': 'legacy',
                    'path.rounded_use_corner_pose_interpolation': 'false',
                    'orientation.straight_left_waist.work_angle_deg': '48',
                    'orientation.straight_right_waist.lead_angle_deg': '3'}),
        ('slerp', {'path.rounded_pose_strategy': 'legacy',
                   'path.rounded_use_corner_pose_interpolation': 'true'}),
    ):
        settings = dict(common, **extra)
        reference = run(args.extractor, cloud, args.output, name+'_rounded', settings)
        spot = run(args.extractor, cloud, args.output, name+'_spot',
                   dict(settings, **{'path.mode': 'spot_weld'}))
        verify(reference, spot, settings)
        print(f'PASS: {name}: pose/position compensation and safety offsets preserved')
    if args.baseline_extractor:
        for mode in ('feature_points', 'adaptive_contour'):
            settings = dict(common, **{'path.mode': mode})
            old = run(args.baseline_extractor, cloud, args.output, mode+'_old', settings)
            new = run(args.extractor, cloud, args.output, mode+'_new', settings)
            assert old == new, f'existing mode changed: {mode}'
            print(f'PASS: existing {mode} output unchanged')
    (args.output / 'spot_weld_audit.json').write_text(json.dumps(report, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
