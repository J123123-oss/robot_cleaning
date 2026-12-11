import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parents[1] / 'motor_control'))
import types

for name in ('rclpy', 'serial', 'std_msgs', 'std_msgs.msg', 'std_srvs', 'std_srvs.srv', 'custom_msgs', 'custom_msgs.srv'):
    sys.modules.setdefault(name, types.ModuleType(name))
sys.modules['rclpy'].node = types.SimpleNamespace(Node=object)
sys.modules['rclpy.node'] = types.SimpleNamespace(Node=object)
sys.modules['rclpy'].init = lambda *a, **k: None
sys.modules['rclpy'].spin = lambda *a, **k: None
sys.modules['rclpy'].shutdown = lambda *a, **k: None
sys.modules['std_msgs.msg'].Float32MultiArray = object
sys.modules['std_msgs.msg'].Int16 = object
sys.modules['std_srvs.srv'].Trigger = object
sys.modules['custom_msgs.srv'].ChargeControl = object
sys.modules['serial'].SerialException = Exception

from charging import (
    bms_checksum,
    crc16_modbus,
    format_hex,
    is_write_multiple_response,
    parse_bms_response,
    should_hold_soc_for_discharge,
    smooth_soc_estimate,
    soc_rate_limits,
    soc_state_is_fresh,
    voltage_to_percentage,
)


def make_frame():
    payload = bytearray(25)
    payload[0:2] = (0x14, 0xB4)  # 53.00 V
    payload[2:4] = (0xFF, 0x9C)  # -1.00 A
    payload[19] = 78  # RSOC, ignored by the parser
    payload[23:25] = (0x0A, 0xAB)  # 0 C (2731 * 0.1 K)
    frame = bytearray((0xDD, 0x03, 0x00, len(payload))) + payload
    checksum = bms_checksum(frame[2:])
    frame += bytes((checksum >> 8, checksum & 0xFF, 0x77))
    return bytes(frame)


def test_parse_c_protocol_bms_response():
    result = parse_bms_response(make_frame())
    assert result == {
        'capacity_percent': 93.0,
        'total_current': -1.0,
        'total_voltage': 53.0,
        'temperature': 0.0,
    }


def test_parse_c_protocol_rejects_bad_checksum():
    frame = bytearray(make_frame())
    frame[-3] ^= 0x01
    assert parse_bms_response(bytes(frame)) is None


def test_voltage_to_percentage_uses_classic_ncm_curve():
    assert voltage_to_percentage(39.0) == 0
    assert voltage_to_percentage(42.9) == 7
    assert voltage_to_percentage(44.2) == 9
    assert voltage_to_percentage(45.5) == 14
    assert voltage_to_percentage(46.54) == 20
    assert voltage_to_percentage(46.8) == 23
    assert voltage_to_percentage(47.29) == 28
    assert voltage_to_percentage(48.05) == 39
    assert voltage_to_percentage(48.1) == 40
    assert voltage_to_percentage(49.4) == 60
    assert voltage_to_percentage(51.35) == 82
    assert voltage_to_percentage(53.5) == 95
    assert voltage_to_percentage(53.8) == 97
    assert voltage_to_percentage(54.3) == 99
    assert voltage_to_percentage(54.6) == 100


def test_voltage_curve_uses_classic_ncm_plateau():
    slope = (voltage_to_percentage(48.1) - voltage_to_percentage(46.8)) / (48.1 - 46.8)
    assert 12.0 <= slope <= 14.0
    # 2026-12-09: 48.15 -> 47.29 V is about 13 points on the standard curve.
    assert 11 <= voltage_to_percentage(48.15) - voltage_to_percentage(47.29) <= 14


def test_voltage_curve_keeps_20pct_low_battery_point():
    assert voltage_to_percentage(46.54) == 20
    assert voltage_to_percentage(46.4) == 19
    assert voltage_to_percentage(39.0) == 0
    assert voltage_to_percentage(38.9) == 0


def test_voltage_curve_is_monotonic_and_matches_classic_ncm():
    voltages = (39.0, 44.85, 46.54, 47.45, 48.1, 48.75,
                49.4, 50.18, 51.09, 52.26, 54.6)
    socs = [voltage_to_percentage(v) for v in voltages]
    assert socs == sorted(socs)
    for low, high, low_soc, high_soc in zip(voltages, voltages[1:], socs, socs[1:]):
        assert (high_soc - low_soc) / (high - low) <= 16.0


def test_smooth_soc_estimate_limits_runtime_voltage_jumps():
    assert smooth_soc_estimate(None, 80.0, 1.0, 30.0, 0.2) == 80.0
    assert smooth_soc_estimate(50.0, 100.0, 1.0, 30.0, 0.2) == 50.2
    assert smooth_soc_estimate(50.0, 100.0, 30.0, 30.0, 0.2) == 56.0


def test_smooth_soc_estimate_slows_downward_movement():
    assert round(smooth_soc_estimate(80.0, 70.0, 1.0, 30.0, 0.2, 0.02), 2) == 79.98
    assert round(smooth_soc_estimate(70.0, 80.0, 1.0, 30.0, 0.2, 0.02), 2) == 70.2


def test_hold_soc_only_for_large_discharge_current():
    assert should_hold_soc_for_discharge(-1.5, 1.0)
    assert not should_hold_soc_for_discharge(-0.5, 1.0)
    assert not should_hold_soc_for_discharge(0.0, 1.0)
    assert not should_hold_soc_for_discharge(3.0, 1.0)


def test_rest_soc_only_speeds_upward_correction():
    assert soc_rate_limits(0.0, 1.0, 0.2, 0.02, 0.05) == (0.05, 0.02)
    assert soc_rate_limits(-0.8, 1.0, 0.2, 0.02, 0.05) == (0.05, 0.02)
    assert soc_rate_limits(-3.0, 1.0, 0.2, 0.02, 0.05) == (0.2, 0.02)
    assert soc_rate_limits(3.0, 1.0, 0.2, 0.02, 0.05) == (0.2, 0.02)


def test_rest_pause_does_not_plunge_soc():
    # 12-09 field: a 2 min pause at 47.0 % dropped 4.8 points while using
    # 0.04 Ah.  Downward correction must stay at the loaded 0.02 %/s rate.
    soc = 47.0
    for _ in range(120):
        up_rate, down_rate = soc_rate_limits(0.0, 1.0, 0.2, 0.02, 0.05)
        soc = smooth_soc_estimate(soc, 41.0, 1.0, 30.0, up_rate, down_rate)
    assert round(soc, 1) == 44.6


def test_soc_state_freshness_window():
    assert soc_state_is_fresh(100.0, 105.0, 600.0) is True
    assert soc_state_is_fresh(100.0, 100.0, 600.0) is True
    assert soc_state_is_fresh(100.0, 701.0, 600.0) is False
    assert soc_state_is_fresh(105.0, 100.0, 600.0) is False
    assert soc_state_is_fresh(100.0, 100.0, 0.0) is False


def test_write_response_is_crc_checked_and_formatted_as_hex():
    request = bytes.fromhex('02 10 30 01 00 02 04 10 03 64 B1')
    response_body = request[:6]
    response = response_body + crc16_modbus(response_body)
    assert is_write_multiple_response(response, request)
    assert format_hex(response) == '02 10 30 01 00 02 1F 3B'
    assert not is_write_multiple_response(response[:-1] + b'\x00', request)


def test_hold_current_zero_disables_freeze():
    """hold_current<=0 关闭大电流冻结，SOC 继续跟随电压换算。"""
    assert should_hold_soc_for_discharge(-20.0, 0.0) is False
    assert should_hold_soc_for_discharge(-20.0, -1.0) is False
    # 显式开启时仍按原语义冻结。
    assert should_hold_soc_for_discharge(-6.0, 5.0) is True


def test_soc_follows_voltage_without_downward_lag():
    """默认参数下 32% 显示值在一个采样周期内就跟到电压查表的 20.4%。"""
    soc = smooth_soc_estimate(32.0, 20.4, 1.0, 0.0, 0.2, 20.0)
    assert round(soc, 1) == 20.4
    assert soc_rate_limits(-4.0, 1.0, 0.2, 20.0, 0.05) == (0.2, 20.0)


def test_default_parameters_report_voltage_derived_soc():
    """默认参数：不滤波、不限向下、不冻结，SOC 等于电压查表结果。"""
    source = Path(__file__).parents[1] / 'motor_control' / 'charging.py'
    text = source.read_text(encoding='utf-8')
    assert "declare_parameter('battery_soc_filter_time_constant', 0.0)" in text
    assert "declare_parameter('battery_soc_max_down_rate', 20.0)" in text
    assert "declare_parameter('battery_soc_hold_current', 0.0)" in text

