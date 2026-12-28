"""Shared operator selection/validation; no ROS, camera or robot side effects."""
from pathlib import Path
import math

BACKENDS = ('corrugated', 'gooseneck')
GOOSENECK_ROLES = (
    ('safe_start', '焊点 1 侧过渡'), ('weld_start', '焊点 1'),
    ('corner_1', '焊点 2'), ('corner_2', '焊点 3 · 单次'),
    ('corner_3', '焊点 4'), ('corner_4', '焊点 5'),
    ('weld_end', '焊点 6'), ('safe_end', '焊点 6 侧过渡'),
    ('pass_a_weld_3', 'A 段焊点 3'), ('pass_a_safe_3', 'A 段 3 侧过渡'),
    ('pass_b_weld_3', 'B 段焊点 3'), ('pass_b_safe_3', 'B 段 3 侧过渡'),
)
GOOSENECK_CHOICES = {
    'gooseneck.pass_mode': ('single', 'split', 'pass_a', 'pass_b', 'dual_groove'),
    'gooseneck.pass_a_direction': ('forward', 'reverse'),
    'gooseneck.pass_b_direction': ('forward', 'reverse'),
    'gooseneck.orientation_mode': ('fixed_workpiece_x', 'joint_bisector', 'shared'),
    'gooseneck.tool_x_positive': ('false', 'true'),
    'gooseneck.tool_z_to_body': ('false', 'true'),
}
GOOSENECK_FIELDS = ('dx', 'dy', 'dz', 'roll', 'pitch', 'yaw')
GOOSENECK_DEFAULTS = {
    'gooseneck.pass_mode': 'single',
    'gooseneck.pass_a_direction': 'forward', 'gooseneck.pass_b_direction': 'forward',
    'gooseneck.pass_a_clearance_mm': '30', 'gooseneck.pass_b_clearance_mm': '35',
    'gooseneck.vertical_length_mm': '40', 'gooseneck.clearance_mm': '30',
    'gooseneck.groove_index': '1', 'gooseneck.tool_x_positive': 'true',
    'gooseneck.tool_z_to_body': 'false',
    'gooseneck.body_tilt_deg': '0',
    'gooseneck.side_lean_deg': '0',
    'gooseneck.orientation_mode': 'shared',
    **{f'gooseneck.{role}.{field}': '0'
       for role, _ in GOOSENECK_ROLES for field in GOOSENECK_FIELDS},
}


def role_enabled(role, mode):
    if role.startswith('pass_a_'):
        return mode in ('split', 'dual_groove', 'pass_a')
    if role.startswith('pass_b_'):
        return mode in ('split', 'dual_groove', 'pass_b')
    if role == 'corner_2':
        return mode == 'single'
    if role in ('safe_start', 'weld_start', 'corner_1'):
        return mode != 'pass_b'
    if role in ('safe_end', 'weld_end', 'corner_3', 'corner_4'):
        return mode != 'pass_a'
    return True


def validate_gooseneck(values):
    for key, default in GOOSENECK_DEFAULTS.items():
        value = str(values.get(key, default)).strip()
        if key in GOOSENECK_CHOICES:
            if value not in GOOSENECK_CHOICES[key]:
                raise ValueError(f'{key} 请选择 {" / ".join(GOOSENECK_CHOICES[key])}')
            continue
        number = float(value)
        if not math.isfinite(number):
            raise ValueError(f'{key} 必须为有限数值')
        if key.endswith('vertical_length_mm'):
            valid = 1 <= number <= 10000
        elif key.endswith('clearance_mm'):
            valid = 0 < number <= 1000
        elif key.endswith('groove_index'):
            if values.get('gooseneck.pass_mode') == 'dual_groove' and number not in (1, 2):
                raise ValueError('双槽模式的 A 段槽号只能是 1 或 2，B 段自动取另一槽')
            valid = number.is_integer() and 1 <= number <= 100
        elif key.endswith('body_tilt_deg'):
            valid = -30 <= number <= 30
        elif key.endswith('side_lean_deg'):
            valid = 0 <= number <= 20
        else:
            valid = abs(number) <= (100 if key.endswith(('.dx', '.dy', '.dz')) else 180)
        if not valid:
            raise ValueError(f'鹅颈槽参数超出范围：{key}')
    if values.get('gooseneck.orientation_mode', 'shared') == 'fixed_workpiece_x':
        if float(values.get('gooseneck.side_lean_deg', '0')) != 0:
            raise ValueError('固定交线X模式要求side_lean_deg=0；左右侧倾会改变X方向')
        for role, _ in GOOSENECK_ROLES:
            if not role_enabled(role, values.get('gooseneck.pass_mode', 'single')):
                continue
            for field in ('pitch', 'yaw'):
                default = values.get('gooseneck.corner_2.' + field, '0') if role.endswith('_weld_3') else '0'
                if float(values.get(f'gooseneck.{role}.{field}', default)) != 0:
                    raise ValueError(f'固定交线X模式要求 {role}.{field}=0；用roll绕固定X调枪角')


def select_backend(overrides):
    name = overrides.get('pipeline.algorithm', 'corrugated')
    if name not in BACKENDS:
        raise ValueError('pipeline.algorithm 必须为 corrugated / gooseneck')
    if name == 'gooseneck':
        parameters = {key: value for key, value in overrides.items()
                      if key.startswith(('gooseneck.', 'roi.'))}
        validate_gooseneck(parameters)
    else:
        parameters = {key: value for key, value in overrides.items()
                      if key != 'pipeline.algorithm' and not key.startswith('gooseneck.')}
    return name, parameters


def preview_command(workspace, source, session, prefix, overrides, config_file=''):
    name, parameters = select_backend(overrides)
    relative = ('gooseneck_weld/install/bin/gooseneck_weld_extractor'
                if name == 'gooseneck' else 'x86_weld_seam_test/install/bin/weld_seam_extractor')
    executable = Path(workspace) / relative
    if not executable.is_file():
        raise FileNotFoundError(f'请先构建并安装对应 SDK：{executable}')
    command = [str(executable), str(source), str(session), prefix]
    if config_file:
        command += ['--config', str(config_file)]
    for key, value in parameters.items():
        command += ['--set', f'{key}={value}']
    return command
