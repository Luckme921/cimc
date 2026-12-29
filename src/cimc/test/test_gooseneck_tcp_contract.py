"""Replay current calibration and ABB serialization entirely in memory."""
import csv
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest

import numpy as np
import yaml
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Pose, PoseArray

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src/cimc'))
from cimc.handeye_abb_bridge_node import (  # noqa: E402
    HandeyeAbbBridgeNode, load_opencv_matrix, quaternion_to_rotation,
)
from cimc.weld_algorithm import preview_command  # noqa: E402


class Recorder:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class InMemoryBridge:
    # Call the production callbacks without constructing a ROS node or socket.
    _poses_callback = HandeyeAbbBridgeNode._poses_callback
    _serialize_for_abb = HandeyeAbbBridgeNode._serialize_for_abb

    def __init__(self, calibration):
        self.require_task_armed = True
        self._armed = True
        self.require_capture_pose = True
        self.matrix_direction = 'tcp_from_camera'
        self.transform = calibration.copy()
        self.base_from_tcp = np.eye(4)
        self.base_from_tcp[:3, 3] = [0.94735, -0.079, 0.71749]
        self.base_from_tcp[:3, :3] = quaternion_to_rotation(
            -0.77967, 0.40899, -0.27723, 0.38469)
        self.send_to_abb = True
        self.max_trajectory_points = 100
        self.output_frame = 'robot_base'
        self.protocol_precision = 6
        self.pose_pub = Recorder()
        self.tx_pub = Recorder()
        self.statuses = []

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time()))

    def get_logger(self):
        return SimpleNamespace(warn=lambda _message: None)

    def _status(self, success, message, **extra):
        self.statuses.append((success, message, extra))


class GooseneckTcpContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        params = yaml.safe_load((ROOT / 'src/cimc/config/handeye_bridge.yaml').read_text())[
            'handeye_abb_bridge_node']['ros__parameters']
        cls.calibration = load_opencv_matrix(params['matrix_file'], params['matrix_key'])
        if params['matrix_translation_unit'] == 'mm':
            cls.calibration[:3, 3] *= 0.001
        if params['matrix_direction'] == 'camera_from_tcp':
            cls.calibration = np.linalg.inv(cls.calibration)
        config = yaml.safe_load((ROOT / 'src/weld_seam_perception/config/gooseneck.yaml').read_text())[
            'weld_seam_node']['ros__parameters']
        cls.settings = dict(item.split('=', 1) for item in config['algorithm_overrides'])
        with tempfile.TemporaryDirectory(prefix='gooseneck_tcp_contract_') as folder:
            command = preview_command(
                ROOT, '/home/mini/scut_weld_data/pointclouds/live_20261104_160336_814.ply',
                folder, 'replay', cls.settings)
            result = subprocess.run(command, capture_output=True, text=True, timeout=30)
            if result.returncode:
                raise AssertionError(result.stderr)
            with (Path(folder) / 'replay_features.csv').open(newline='') as stream:
                cls.rows = list(csv.DictReader(stream))

    def test_default_axes_preserve_reference_sign_and_physical_z_convention(self):
        self.assertEqual(self.settings['gooseneck.tool_x_positive'], 'true')
        self.assertEqual(self.settings['gooseneck.tool_z_to_body'], 'false')
        capture_axes = self.calibration[:3, :3].T
        for row in self.rows:
            rotation = quaternion_to_rotation(*(float(row[key]) for key in ('qx', 'qy', 'qz', 'qw')))
            # Fixture-specific check: avoid an unnecessary near-180 degree X flip.
            self.assertGreater(float(rotation[:, 0] @ capture_axes[:, 0]), 0.4)
            reference = np.array([float(row['reference_intersection_'+k]) for k in 'xyz'])
            np.testing.assert_allclose(rotation[:, 0], reference, atol=1e-9)
            self.assertLess(float(row['tool_x_intersection_error_deg']), 1e-7)
            np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-9)
            self.assertAlmostEqual(float(np.linalg.det(rotation)), 1.0)
            body = np.array([float(row[f'world_torch_body_axis_{axis}']) for axis in 'xyz'])
            np.testing.assert_allclose(rotation[:, 2], -body, atol=1e-9)

    def test_production_transform_and_abb_frame_preserve_all_eight_poses(self):
        self.assert_wire_contract(self.rows)

    def test_split_pass_order_offsets_and_abb_contract(self):
        source = '/home/mini/scut_weld_data/pointclouds/live_20261104_160336_814.ply'
        with tempfile.TemporaryDirectory() as folder:
            def extract(**settings):
                values = dict(self.settings)
                values.update({'gooseneck.' + k: v for k, v in settings.items()})
                command = preview_command(ROOT, source, folder, 'passes', values)
                subprocess.run(command, check=True, capture_output=True, text=True, timeout=30)
                with (Path(folder) / 'passes_features.csv').open(newline='') as stream:
                    return list(csv.DictReader(stream))

            def xyz(row):
                return np.array([float(row[k]) for k in 'xyz'])

            def pose(row):
                return [float(row[k]) for k in ('x', 'y', 'z', 'qw', 'qx', 'qy', 'qz')]

            offsets = {'pass_a_weld_3.dx': '2', 'pass_b_weld_3.dx': '-3',
                       'pass_a_weld_3.roll': '4', 'pass_b_weld_3.roll': '-9',
                       'pass_a_safe_3.dy': '1', 'pass_b_safe_3.dy': '-2',
                       'pass_a_safe_3.roll': '6', 'pass_b_safe_3.roll': '-7'}
            a = extract(pass_mode='pass_a', **offsets)
            b = extract(pass_mode='pass_b', **offsets)
            self.assertEqual([r['weld_number'] for r in a], list('01230'))
            self.assertEqual([r['weld_number'] for r in b], list('034560'))
            for path in (a, b):
                self.assert_wire_contract(path)
            for weld, safe, dx, dy, distance in [(a[3], a[4], 2, 1, 30), (b[1], b[0], -3, -2, 35)]:
                np.testing.assert_allclose(xyz(weld)-xyz(self.rows[3]), [dx, 0, 0], atol=1e-8)
                body = np.array([float(weld['world_torch_body_axis_'+k]) for k in 'xyz'])
                np.testing.assert_allclose(xyz(safe)-xyz(weld), distance*body+[0,dy,0], atol=1e-8)
                self.assertFalse(np.allclose(pose(weld)[3:], pose(safe)[3:]))
            for reverse_a in (False, True):
                for reverse_b in (False, True):
                    rows = extract(pass_mode='split', pass_a_direction='reverse' if reverse_a else 'forward',
                                   pass_b_direction='reverse' if reverse_b else 'forward', **offsets)
                    expected = (a[::-1] if reverse_a else a) + (b[::-1] if reverse_b else b)
                    self.assertEqual([r['position_offset_group'] for r in rows],
                                     [r['position_offset_group'] for r in expected])
                    self.assertEqual([r['weld_enabled'] for r in rows], list('01110011110'))
                    self.assertEqual([int(r['order']) for r in rows], list(range(11)))
                    np.testing.assert_allclose(list(map(pose, rows)), list(map(pose, expected)))
                    self.assert_wire_contract(rows)

    def test_dual_groove_assignment_directions_and_partial_views(self):
        data = Path('/home/mini/scut_weld_data/pointclouds')
        source = data / 'live_20261104_160017_391.ply'
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)

            def extract(cloud, slot, mode='dual_groove', a='forward', b='forward', fail=False):
                params = {**self.settings, 'gooseneck.pass_mode': mode,
                          'gooseneck.groove_index': str(slot), 'gooseneck.pass_a_direction': a,
                          'gooseneck.pass_b_direction': b, 'gooseneck.pass_a_weld_3.dx': '1',
                          'gooseneck.pass_b_weld_3.dx': '-2'}
                prefix = 'reject' if fail else 'preview'
                cmd = preview_command(ROOT, cloud, folder, prefix, params)
                result = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
                path = folder / f'{prefix}_features.csv'
                if fail:
                    self.assertNotEqual(result.returncode, 0)
                    self.assertFalse(path.exists())
                    return result.stderr
                self.assertEqual(result.returncode, 0, result.stderr)
                with path.open(newline='') as stream:
                    return list(csv.DictReader(stream))

            def welds(rows):
                return np.array([[float(r[k]) for k in 'xyz'] for r in rows if r['weld_enabled'] == '1'])

            references = {}
            for slot in (1, 2):
                first = extract(source, slot, 'pass_a')
                second = extract(source, 3-slot, 'pass_b')
                references[slot] = welds(first + second)
                for a in ('forward', 'reverse'):
                    for b in ('forward', 'reverse'):
                        rows = extract(source, slot, a=a, b=b)
                        expected = (first if a == 'forward' else first[::-1]) + (
                            second if b == 'forward' else second[::-1])
                        for key in ('groove', 'pass_id', 'weld_number', 'position_offset_group'):
                            self.assertEqual([r[key] for r in rows], [r[key] for r in expected])
                        self.assertEqual([r['groove_order'] for r in rows], list('01234012345'))
                        for r, ref in zip(rows, expected):
                            for k in ('x', 'y', 'z', 'qw', 'qx', 'qy', 'qz'):
                                self.assertAlmostEqual(float(r[k]), float(ref[k]), places=8)
                        self.assert_wire_contract(rows)

            # The old full-path extraction requires both uprights. Occlude only
            # the unused uprights, then truncate A behind its visible corner.
            header, body = source.read_bytes().split(b'end_header\n', 1)
            points = np.frombuffer(body, dtype='<f4').reshape(-1, 6)
            x, y = points[:, :2].T

            def crop(mask):
                subset = points[mask]
                ply = folder / 'crop.ply'
                ply.write_bytes(header.replace(str(len(points)).encode(), str(len(subset)).encode())
                                + b'end_header\n' + subset.tobytes())
                return ply

            for slot, mask in (
                    (1, ~(((abs(x+72) < 15) | (abs(x-25) < 14)) & (y < 110))),
                    (1, ~(((x > -110) & (x < -35)) | ((abs(x-25) < 14) & (y < 110)))),
                    (2, (x > -170) & (x < 95))):
                cloud = crop(mask)
                extract(cloud, slot, 'single', fail=True)
                rows = extract(cloud, slot)
                self.assert_wire_contract(rows)
                # Fixture repeatability only, not a robot accuracy tolerance.
                delta = np.linalg.norm(welds(rows)-references[slot], axis=1)
                self.assertLess(delta.max(), 2.0, delta)

            extract(data / 'live_20261104_160336_814.ply', 1, fail=True)
            extract(crop((x > -130) & (x < 95)), 2, fail=True)  # missing B3
            extract(crop(x > -150), 1, fail=True)  # missing A1/2/3
            # Preserve the front face but remove the actual B3 seam cluster.
            b3 = references[1][3] + [2, 0, 0]  # undo test offset
            extract(crop(np.linalg.norm(points[:, :3]-b3, axis=1) > 15), 1, fail=True)
            with self.assertRaisesRegex(ValueError, 'A 段槽号'):
                extract(source, 3)

            # The Dec 28 left wall flares beyond the old search window. The
            # earlier narrow crop actually lacks the two outer uprights.
            wide = data / 'live_20261228_201355_643.ply'
            narrow = data / 'live_20261228_193927_423.ply'
            if wide.exists() and narrow.exists():
                outer = extract(wide, 1)
                self.assertEqual([r['groove'] for r in outer], list('11111222222'))
                self.assertAlmostEqual(float(outer[1]['raw_x']), -199, delta=3)
                self.assertAlmostEqual(float(outer[-2]['raw_x']), 133, delta=3)
                self.assert_wire_contract(outer)
                self.assertIn('左竖缝无实测点', extract(narrow, 1, fail=True))
                inner = extract(narrow, 2)
                self.assertEqual([r['groove'] for r in inner], list('22222111111'))
                self.assert_wire_contract(inner)

    def test_current_goose_and_wave_configs_use_identical_frame_contract(self):
        config = yaml.safe_load((ROOT / 'src/weld_seam_perception/config/weld_seam.yaml').read_text())[
            'weld_seam_node']['ros__parameters']
        settings = dict(item.split('=', 1) for item in config['algorithm_overrides'])
        cases = (
            ('gooseneck', 'live_20261202_215306_519', None),
            ('corrugated', 'live_20260924_095031_427', None),
            ('corrugated', 'capture_1790216105559', None),
            ('corrugated', 'live_20260924_095031_427', 'spot_weld'),
        )
        with tempfile.TemporaryDirectory(prefix='both_workpiece_frames_') as folder:
            for backend, stem, mode in cases:
                with self.subTest(backend=backend, cloud=stem, mode=mode):
                    overrides = dict(settings, **{'pipeline.algorithm': backend})
                    # Both historical fixtures are already cropped. The user's
                    # live ROI can belong to a different workpiece/photo pose.
                    overrides['roi.enable'] = 'false'
                    if mode:
                        overrides['path.mode'] = mode
                    command = preview_command(ROOT,
                        f'/home/mini/scut_weld_data/pointclouds/{stem}.ply',
                        folder, 'replay', overrides)
                    result = subprocess.run(command, capture_output=True, text=True, timeout=30)
                    self.assertEqual(result.returncode, 0, result.stderr)
                    with (Path(folder) / 'replay_features.csv').open(newline='') as stream:
                        rows = list(csv.DictReader(stream))
                    if mode == 'spot_weld':
                        self.assertEqual(len(rows), 4)
                        self.assertEqual([row['weld_enabled'] for row in rows], ['0', '1', '1', '0'])
                    if backend == 'corrugated':
                        self.assert_tool_x_arrows(Path(folder) / 'replay_result.ply', rows)
                    self.assert_wire_contract(rows)

    def assert_tool_x_arrows(self, path, rows):
        header, body = path.read_bytes().split(b'end_header\n', 1)
        count = int(header.split(b'element vertex ')[1].splitlines()[0])
        vertices = np.frombuffer(body, dtype=[('xyz', '<f4', 3), ('rgb', 'u1', 3)], count=count)
        arrows = vertices[-128*len(rows):].reshape(len(rows), 128)
        self.assertTrue(np.all(arrows['rgb'] == [180, 255, 0]))
        for row, arrow in zip(rows, arrows):
            position = np.array([float(row[k]) for k in 'xyz'])
            rotation = quaternion_to_rotation(*(float(row[k]) for k in ('qx', 'qy', 'qz', 'qw')))
            np.testing.assert_allclose(arrow['xyz'][79]-position, 16*rotation[:, 0], atol=1e-4)

    def assert_wire_contract(self, rows):
        self.assertTrue(1 <= len(rows) <= 100)
        source = PoseArray()
        source.header.frame_id = 'camera_link'
        expected_camera = []
        for row in rows:
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = [float(row[k])*0.001 for k in 'xyz']
            pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = [
                float(row[k]) for k in ('qw', 'qx', 'qy', 'qz')]
            source.poses.append(pose)
            transform = np.eye(4)
            transform[:3, 3] = [float(row[k])*0.001 for k in 'xyz']
            transform[:3, :3] = quaternion_to_rotation(
                *(float(row[k]) for k in ('qx', 'qy', 'qz', 'qw')))
            expected_camera.append(transform)
        bridge = InMemoryBridge(self.calibration)
        capture = bridge.base_from_tcp.copy()
        bridge._poses_callback(source)
        self.assertTrue(bridge.statuses[-1][0])
        self.assertEqual(len(bridge.pose_pub.messages), 1)
        self.assertEqual(len(bridge.tx_pub.messages), 1)
        output = bridge.pose_pub.messages[0]
        wire = bridge.tx_pub.messages[0].data
        self.assertEqual(output.header.frame_id, 'robot_base')
        self.assertEqual(len(output.poses), len(rows))
        lines = wire.splitlines()
        self.assertEqual(len(lines), len(rows)+2)
        self.assertEqual(lines[0], f'TRAJECTORY_BEGIN:{len(rows)}')
        self.assertEqual(lines[-1], 'TRAJECTORY_END')
        for i, camera in enumerate(expected_camera):
            expected = capture @ self.calibration @ camera
            prefix, payload = lines[i+1].split(':', 1)
            self.assertEqual(prefix, f'P{i+1}')
            values = [float(item) for item in payload.split(',')]
            self.assertEqual(len(values), 7)
            np.testing.assert_allclose(values[:3], expected[:3, 3]*1000, atol=1e-6, rtol=0)
            rotation = quaternion_to_rotation(values[4], values[5], values[6], values[3])
            np.testing.assert_allclose(rotation, expected[:3, :3], atol=2e-6, rtol=0)
        self.assertFalse(bridge._armed)
        self.assertIsNone(bridge.base_from_tcp)
        print(f'PASS: {len(rows)} poses -> current hand-eye -> ABB mm/wxyz text (in-memory only)')


if __name__ == '__main__':
    unittest.main()
