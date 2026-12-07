"""Offline checks for the operator form; no Tk display or hardware needed."""

import sys
import hashlib
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from cimc.weld_operator_setup import (  # noqa: E402
    CAMERA_FIELDS, GROUP_DEFAULTS, GROUP_LABELS, ROI_KEYS, WELD_COMMON, SetupWindow, PreviewWindow,
    MODES, MODE_HELP,
    algorithm_scope_text,
    active_overrides, camera_save_directory, replace_active_overrides,
    replace_camera_parameters, replace_handeye_parameters,
    inspect_handeye_matrix, viewer_command, camera_direct_environment,
    preview_failure_explanation,
    result_preview_command, viewer_log_tail,
)


class Value:
    def __init__(self, value):
        self.value = value

    def get(self):
        return self.value

    def set(self, value):
        self.value = value


class OperatorConfigTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        root = Path(__file__).resolve().parents[3]
        cls.weld_text = (root / 'src/weld_seam_perception/config/weld_seam.yaml').read_text()
        cls.camera_text = (root / 'src/chishine_camera_ros2/config/camera.yaml').read_text()
        cls.handeye_text = (root / 'src/cimc/config/handeye_bridge.yaml').read_text()

    def make_form(self):
        form = SetupWindow.__new__(SetupWindow)
        form.original = active_overrides(self.weld_text)
        form.camera_params = yaml.safe_load(self.camera_text)[
            'chishine_camera_node']['ros__parameters']
        form.vars = {'roi.enable': Value(form.original.get('roi.enable', 'false'))}
        for key in ROI_KEYS[1:]:
            form.vars[key] = Value(form.original.get(
                key, '-inf' if 'min_' in key else 'inf'))
        form.vars['path.mode'] = Value(form.original.get('path.mode', 'feature_points'))
        for group, defaults in GROUP_DEFAULTS.items():
            for axis, default in zip('xyz', defaults):
                key = f'offset.{group}.{axis}'
                form.vars[key] = Value(form.original.get(key, str(default)))
        for key, _label, default in WELD_COMMON:
            form.vars[key] = Value(form.original.get(key, default))
        form.camera_vars = {key: Value(str(form.camera_params[key]))
                            for key, _label in CAMERA_FIELDS}
        return form

    def test_unchanged_inputs_do_not_rewrite_yaml(self):
        form = self.make_form()
        self.assertEqual(form.changes(), {})
        self.assertEqual(form.camera_changes(), {})

    def test_algorithm_labels_identify_scope_and_actual_config(self):
        self.assertEqual(set(GROUP_LABELS), set(GROUP_DEFAULTS))
        for backend, name in (('corrugated', '波纹板'), ('gooseneck', '鹅颈槽')):
            config = Path('/tmp/operator_test') / f'{backend}.yaml'
            text = algorithm_scope_text(backend, config)
            self.assertIn(f'当前工件算法：{name}', text)
            self.assertIn(str(config), text)
            self.assertIn('另一工件的专用参数不参与', text)
            self.assertIn('ROI 共用', text)

    def test_camera_edit_reaches_viewer_and_yaml(self):
        form = self.make_form()
        form.camera_vars['depth_exposure'].value = '15000'
        changes = form.camera_changes()
        self.assertEqual(changes, {'depth_exposure': '15000.0'})
        updated = replace_camera_parameters(self.camera_text, changes)
        params = yaml.safe_load(updated)['chishine_camera_node']['ros__parameters']
        self.assertEqual(params['depth_exposure'], 15000)
        command = viewer_command('/tmp/viewer', camera_save_directory(params),
                                 '/tmp/manifest', form.current_camera_params(),
                                 {key: form.vars[key].get() for key in ROI_KEYS})
        self.assertEqual(command[command.index('--exposure') + 1], '15000.0')
        self.assertEqual(command[command.index('--attempts') + 1], '3')
        self.assertEqual(command[command.index('--max-display-points') + 1], '150000')
        self.assertEqual(command[command.index('--fullscreen') + 1], 'true')

    def test_result_preview_cold_starts_in_session_directory(self):
        with tempfile.TemporaryDirectory(prefix='operator_result_test_', dir='/tmp') as directory:
            result = Path(directory) / 'operator_preview_001_result.ply'
            result.touch()
            with patch('cimc.weld_operator_setup.shutil.which', return_value='/usr/bin/code'):
                self.assertEqual(result_preview_command(result), [
                    '/usr/bin/code', '--new-window', str(result.parent), str(result)])
            with patch('cimc.weld_operator_setup.shutil.which',
                       side_effect=lambda name: '/usr/bin/xdg-open' if name == 'xdg-open' else None):
                self.assertEqual(result_preview_command(result),
                                 ['/usr/bin/xdg-open', str(result.parent)])

    def test_viewer_s_key_imports_roi_before_viewer_exits(self):
        form = self.make_form()
        form.ply_label = Mock()
        form.status = Mock()
        form.update_review = Mock()
        form.preview_signature = 'stale'
        form.viewer_manifest_time = None
        form.viewer_saved_this_run = False
        with tempfile.TemporaryDirectory(prefix='operator_viewer_test_', dir='/tmp') as directory:
            form.manifest = Path(directory) / 'snapshot.yaml'
            saved = Path(directory) / 'saved.ply'
            saved.touch()
            form.manifest.write_text(yaml.safe_dump({
                'ply': str(saved), 'roi.enable': True,
                'roi.min_x': -20.5, 'roi.max_x': 120.0,
            }), encoding='utf-8')
            form.import_viewer_snapshot()
            self.assertEqual(form.ply, saved)
            self.assertEqual(form.vars['roi.enable'].get(), 'true')
            self.assertEqual(form.vars['roi.min_x'].get(), '-20.5')
            self.assertTrue(form.viewer_saved_this_run)
            self.assertIsNone(form.preview_signature)
            form.update_review.assert_called_once()
            form.import_viewer_snapshot()
            form.update_review.assert_called_once()

    def test_viewer_poll_keeps_gui_responsive_until_q(self):
        form = self.make_form()
        form.root = Mock()
        form.status = Mock()
        form.viewer_process = Mock()
        form.viewer_process.poll.side_effect = [None, 0]
        form.viewer_manifest_time = None
        form.viewer_saved_this_run = True
        form.viewer_running = True
        with tempfile.TemporaryDirectory(prefix='operator_viewer_test_', dir='/tmp') as directory:
            form.manifest = Path(directory) / 'missing.yaml'
            form.poll_viewer()
            form.root.after.assert_called_once()
            self.assertTrue(form.viewer_running)
            form.poll_viewer()
            self.assertFalse(form.viewer_running)
            self.assertIsNone(form.viewer_process)

    def test_viewer_saved_snapshot_does_not_raise_false_camera_error_on_exit(self):
        form = self.make_form()
        form.root = Mock()
        form.status = Mock()
        form.viewer_process = Mock()
        form.viewer_process.poll.return_value = 1
        form.viewer_manifest_time = None
        form.viewer_saved_this_run = True
        form.viewer_running = True
        with tempfile.TemporaryDirectory(prefix='operator_viewer_test_', dir='/tmp') as directory:
            form.manifest = Path(directory) / 'missing.yaml'
            form.viewer_log = Path(directory) / 'live_viewer.log'
            with patch('cimc.weld_operator_setup.messagebox.showerror') as error:
                form.poll_viewer()
                error.assert_not_called()
        self.assertFalse(form.viewer_running)
        self.assertIn('已成功保存', form.status.set.call_args.args[0])

    def test_viewer_failure_shows_actual_sdk_error_and_log_path(self):
        form = self.make_form()
        form.root = Mock()
        form.status = Mock()
        form.viewer_process = Mock()
        form.viewer_process.poll.return_value = 1
        form.viewer_manifest_time = None
        form.viewer_saved_this_run = False
        form.viewer_running = True
        with tempfile.TemporaryDirectory(prefix='operator_viewer_test_', dir='/tmp') as directory:
            form.manifest = Path(directory) / 'missing.yaml'
            form.viewer_log = Path(directory) / 'live_viewer.log'
            form.viewer_log.write_text('Discovery 1/3: devices=0\nError: No camera found\n')
            self.assertIn('No camera found', viewer_log_tail(form.viewer_log))
            with patch('cimc.weld_operator_setup.messagebox.showerror') as error:
                form.poll_viewer()
                message = error.call_args.args[1]
                self.assertIn('No camera found', message)
                self.assertIn(str(form.viewer_log), message)

    def test_unsafe_rounded_boundary_failure_has_chinese_guidance(self):
        message = preview_failure_explanation(
            'rounded features: cannot select measured end boundary on supported seam')
        self.assertIn('末端', message)
        self.assertIn('拒绝输出', message)
        self.assertIn('不要单纯放大吸附距离', message)

    def test_camera_viewer_bypasses_proxy_without_changing_parent(self):
        with patch.dict(os.environ, {'HTTP_PROXY': 'http://127.0.0.1:7688',
                                     'NO_PROXY': 'localhost'}):
            environment = camera_direct_environment()
            self.assertEqual(environment['NO_PROXY'], '*')
            self.assertEqual(environment['no_proxy'], '*')
            self.assertEqual(os.environ['NO_PROXY'], 'localhost')

    def test_common_weld_edit_reaches_algorithm_override(self):
        form = self.make_form()
        form.vars['path.rounded_corner_spacing'].value = '4'
        changes = form.changes()
        self.assertEqual(changes, {'path.rounded_corner_spacing': '4'})
        updated = replace_active_overrides(self.weld_text, changes)
        self.assertEqual(active_overrides(updated)['path.rounded_corner_spacing'], '4')

    def test_spot_mode_and_waist_offsets_roundtrip_without_changing_other_settings(self):
        from cimc.weld_algorithm import select_backend
        self.assertIn('spot_weld', MODES)
        self.assertIn('逐点启停焊接', MODE_HELP['spot_weld'])
        form = self.make_form()
        form.vars['pipeline.algorithm'] = Value('corrugated')
        form.vars['path.mode'].set('spot_weld')
        form.vars['offset.straight_left_waist.x'].set('1.25')
        form.vars['orientation.straight_right_waist.lead_angle_deg'].set('3')
        settings = active_overrides(replace_active_overrides(self.weld_text, form.changes()))
        self.assertEqual(settings['path.mode'], 'spot_weld')
        self.assertEqual(settings['offset.straight_left_waist.x'], '1.25')
        self.assertEqual(settings['orientation.straight_right_waist.lead_angle_deg'], '3')
        self.assertEqual(settings['roi.min_x'], form.original['roi.min_x'])
        backend, parameters = select_backend(settings)
        self.assertEqual(backend, 'corrugated')
        self.assertEqual(parameters['path.mode'], 'spot_weld')
        for invalid in ('-85', '85', 'nan'):
            form.vars['orientation.straight_right_waist.lead_angle_deg'].set(invalid)
            with self.assertRaises(ValueError):
                form.changes()

    def test_editing_previously_absent_offset_is_written(self):
        form = self.make_form()
        key = 'offset.straight_right_waist.x'
        form.original.pop(key, None)
        form.vars[key].value = '1.75'
        self.assertEqual(form.changes()[key], '1.75')
        text = replace_active_overrides(self.weld_text, form.changes())
        self.assertEqual(active_overrides(text)[key], '1.75')

    def test_switch_gooseneck_and_new_rotation_are_written(self):
        from cimc.weld_algorithm import GOOSENECK_DEFAULTS, select_backend
        form = self.make_form()
        form.vars.update({key: Value(value) for key, value in GOOSENECK_DEFAULTS.items()})
        form.vars['pipeline.algorithm'] = Value('gooseneck')
        form.vars['gooseneck.corner_2.pitch'] = Value('6')
        changes = form.changes()
        text = replace_active_overrides(self.weld_text, changes)
        settings = active_overrides(text)
        self.assertEqual(settings['pipeline.algorithm'], 'gooseneck')
        self.assertEqual(settings['gooseneck.corner_2.pitch'], '6')
        name, values = select_backend(settings)
        self.assertEqual(name, 'gooseneck')
        self.assertNotIn('path.mode', values)
        self.assertNotIn('offset.protruding_left.x', values)
        settings['pipeline.algorithm'] = 'corrugated'
        _name, values = select_backend(settings)
        self.assertIn('path.mode', values)
        self.assertNotIn('gooseneck.corner_2.pitch', values)

    def test_gooseneck_body_tilt_is_saved_and_bounded(self):
        from cimc.weld_algorithm import GOOSENECK_DEFAULTS, select_backend
        form = self.make_form()
        form.vars.update({key: Value(value) for key, value in GOOSENECK_DEFAULTS.items()})
        form.vars['pipeline.algorithm'] = Value('gooseneck')
        form.vars['gooseneck.body_tilt_deg'].set('15')
        text = replace_active_overrides(self.weld_text, form.changes())
        self.assertEqual(active_overrides(text)['gooseneck.body_tilt_deg'], '15')
        name, params = select_backend(active_overrides(text))
        self.assertEqual(name, 'gooseneck')
        self.assertEqual(params['gooseneck.body_tilt_deg'], '15')
        for invalid in ('31', '-31', 'nan', 'inf'):
            form.vars['gooseneck.body_tilt_deg'].set(invalid)
            with self.assertRaises(ValueError):
                form.changes()
        form.vars['gooseneck.body_tilt_deg'].set('0')
        form.vars['gooseneck.side_lean_deg'].set('10')
        self.assertEqual(form.changes()['gooseneck.side_lean_deg'], '10')
        for invalid in ('-1', '21', 'nan'):
            form.vars['gooseneck.side_lean_deg'].set(invalid)
            with self.assertRaises(ValueError):
                form.changes()

    def test_first_goose_selection_seeds_profile_without_overwriting_edits(self):
        from cimc.weld_algorithm import GOOSENECK_DEFAULTS
        form = self.make_form()
        form.workspace = Path(__file__).resolve().parents[3]
        form.goose_profile_loaded = False
        # This case models a wave-only YAML, not a saved field goose profile.
        form.original = {key: value for key, value in form.original.items()
                         if not key.startswith('gooseneck.')}
        form.vars.update({key: Value(value) for key, value in GOOSENECK_DEFAULTS.items()})
        form.vars['pipeline.algorithm'] = Value('gooseneck')
        form.vars['gooseneck.corner_2.roll'].set('6')
        form.status = Mock()
        form.mark_changed = Mock()
        form.backend_changed()
        self.assertEqual(form.vars['gooseneck.orientation_mode'].get(), 'fixed_workpiece_x')
        self.assertEqual(form.vars['gooseneck.corner_2.roll'].get(), '6')
        self.assertEqual(form.changes()['gooseneck.orientation_mode'], 'fixed_workpiece_x')
        form.vars['gooseneck.orientation_mode'].set('shared')
        form.backend_changed()
        self.assertEqual(form.vars['gooseneck.orientation_mode'].get(), 'shared')

    def test_fixed_x_rejects_angles_that_would_change_x_but_allows_roll(self):
        from cimc.weld_algorithm import GOOSENECK_DEFAULTS, validate_gooseneck
        values = dict(GOOSENECK_DEFAULTS)
        values['gooseneck.orientation_mode'] = 'fixed_workpiece_x'
        values['gooseneck.corner_2.roll'] = '25'
        validate_gooseneck(values)
        for key in ('gooseneck.corner_2.pitch', 'gooseneck.safe_start.yaw',
                    'gooseneck.side_lean_deg'):
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, '固定交线X'):
                validate_gooseneck(dict(values, **{key: '1'}))

    def test_fixed_x_preview_still_identifies_goose_camera_offsets(self):
        preview = PreviewWindow.__new__(PreviewWindow)
        preview.detail = Value('')
        row = dict(tool_x_reference='base_front_intersection', order='3', groove='1',
                   feature_type='corner_2', position_offset_group='corner_2',
                   roll='5', pitch='0', yaw='0', orientation_mode='fixed_workpiece_x',
                   tool_x_intersection_error_deg='0')
        preview.selected_row = lambda: row
        preview.show_selection()
        self.assertIn('gooseneck.corner_2.dx', preview.detail.get())
        self.assertIn('相机轴', preview.detail.get())
        self.assertIn('X偏离有向交线：0°', preview.detail.get())

    def test_reject_exposure_longer_than_frame_and_even_corner_count(self):
        form = self.make_form()
        form.camera_vars['depth_exposure'].value = '25000'
        with self.assertRaises(ValueError):
            form.camera_changes()
        form.vars['path.rounded_corner_point_count'].value = '4'
        with self.assertRaises(ValueError):
            form.changes()

    def test_handeye_matrix_validation_and_direction_write(self):
        params = yaml.safe_load(self.handeye_text)[
            'handeye_abb_bridge_node']['ros__parameters']
        matrix, digest = inspect_handeye_matrix(params['matrix_file'], params['matrix_key'])
        self.assertEqual(matrix.shape, (4, 4))
        self.assertEqual(len(digest), 64)
        changed = replace_handeye_parameters(
            self.handeye_text, {'matrix_direction': 'camera_from_tcp'})
        self.assertEqual(yaml.safe_load(changed)[
            'handeye_abb_bridge_node']['ros__parameters']['matrix_direction'],
            'camera_from_tcp')
        self.assertIn('send_to_abb: true', changed)

    def test_final_approval_writes_three_temp_configs_only(self):
        form = self.make_form()
        params = yaml.safe_load(self.handeye_text)[
            'handeye_abb_bridge_node']['ros__parameters']
        form.handeye_params = params
        form.handeye_vars = {key: Value(str(params[key])) for key in (
            'matrix_file', 'matrix_key', 'matrix_direction', 'matrix_translation_unit')}
        form.handeye_vars['matrix_direction'].value = 'camera_from_tcp'
        form.camera_vars['depth_exposure'].value = '15000'
        form.vars['path.rounded_corner_spacing'].value = '4'
        form.vars['roi.enable'].value = 'true'
        form.vars['roi.min_x'].value = '-100.25'
        form.vars['offset.protruding_left.x'].value = '3.75'
        form.original_text = self.weld_text
        form.original_hash = hashlib.sha256(self.weld_text.encode()).hexdigest()
        form.camera_hash = hashlib.sha256(self.camera_text.encode()).hexdigest()
        form.handeye_hash = hashlib.sha256(self.handeye_text.encode()).hexdigest()
        _matrix, digest = inspect_handeye_matrix(params['matrix_file'], params['matrix_key'])
        form.initial_matrix_hash = digest
        form.verified_matrix_digest = digest
        form.matrix_verified = Value(True)
        form.viewer_running = False
        form.ply = None
        form.preview_rows = [{'order': '0'}]
        form.preview_result_ply = None
        form.preview_warnings = []
        form.preview_signature = form.signature(
            form.changes(), form.camera_changes(), form.handeye_changes()[0], digest)
        form.root = Mock()
        with tempfile.TemporaryDirectory(prefix='operator_approve_test_', dir='/tmp') as directory:
            base = Path(directory)
            form.workspace = base
            form.session = base / 'session'
            form.session.mkdir()
            form.config_path = base / 'weld_seam.yaml'
            form.camera_path = base / 'camera.yaml'
            form.handeye_path = base / 'handeye_bridge.yaml'
            form.config_path.write_text(self.weld_text)
            form.camera_path.write_text(self.camera_text)
            form.handeye_path.write_text(self.handeye_text)
            with patch('cimc.weld_operator_setup.messagebox.askyesno', return_value=True), \
                    patch('cimc.weld_operator_setup.messagebox.showerror') as error:
                form.approved = False
                form.approve()
                error.assert_not_called()
            self.assertTrue(form.approved)
            self.assertEqual(active_overrides(form.config_path.read_text())[
                'path.rounded_corner_spacing'], '4')
            written = active_overrides(form.config_path.read_text())
            self.assertEqual(written['roi.enable'], 'true')
            self.assertEqual(written['roi.min_x'], '-100.25')
            self.assertEqual(written['offset.protruding_left.x'], '3.75')
            self.assertEqual(yaml.safe_load(form.camera_path.read_text())[
                'chishine_camera_node']['ros__parameters']['depth_exposure'], 15000)
            self.assertEqual(yaml.safe_load(form.handeye_path.read_text())[
                'handeye_abb_bridge_node']['ros__parameters']['matrix_direction'],
                'camera_from_tcp')
            self.assertTrue((form.session / 'approval.json').is_file())


if __name__ == '__main__':
    unittest.main()
