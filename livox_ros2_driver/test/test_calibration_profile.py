"""Adopted sensor values and ownership must survive migration unchanged."""
from pathlib import Path
import yaml

BASE = Path(__file__).parents[1]


def test_adopted_calibration_numbers_are_unchanged():
    original = yaml.safe_load((BASE/'test/reference/horizon_imu_20261103.yaml').read_text())[
        'horizon_imu']['ros__parameters']
    profile = yaml.safe_load((BASE/'config/horizon_imu_3WEDH7600100051.yaml').read_text())[
        '/**']['ros__parameters']
    for name in ('gyro_bias_rad_s', 'gyro_variance', 'acceleration_variance'):
        assert profile[name] == original[name]
    assert profile['imu_calibration_enabled'] is True
    assert profile['imu_calibration_broadcast_code'] == '3WEDH7600100051'
    assert profile['imu_acceleration_unit'] == 'm_s2'


def load_calibrator():
    import importlib.util
    from importlib.machinery import SourceFileLoader
    loader = SourceFileLoader('driver_calibration_tool', str(BASE/'scripts/horizon_imu_calibrate'))
    spec = importlib.util.spec_from_loader(loader.name, loader)
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    return module


def test_calibration_tool_rejects_previously_bias_corrected_or_unknown_input():
    import pytest
    from rcl_interfaces.msg import ParameterValue, ParameterType
    tool = load_calibrator()
    si = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value='m_s2')
    disabled = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=False)
    enabled = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=True)
    tool.validate_input([disabled, si, enabled], 'm_s2')
    with pytest.raises(RuntimeError, match='apply_imu_calibration'):
        tool.validate_input([enabled, si, enabled], 'm_s2')
    with pytest.raises(RuntimeError, match='apply_imu_calibration'):
        tool.validate_input([ParameterValue(), si, enabled], 'm_s2')
    with pytest.raises(RuntimeError, match='acceleration unit'):
        tool.validate_input([disabled, si, enabled], 'g')

    with pytest.raises(RuntimeError, match='enable_imu'):
        tool.validate_input([disabled, si, disabled], 'm_s2')
