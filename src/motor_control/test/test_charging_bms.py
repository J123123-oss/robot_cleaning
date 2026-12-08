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
        'capacity_percent': 92.0,
        'total_current': -1.0,
        'total_voltage': 53.0,
        'temperature': 0.0,
    }


def test_parse_c_protocol_rejects_bad_checksum():
    frame = bytearray(make_frame())
    frame[-3] ^= 0x01
    assert parse_bms_response(bytes(frame)) is None


def test_voltage_to_percentage_uses_calibrated_curve():
    assert voltage_to_percentage(42.9) == 0
    assert voltage_to_percentage(46.8) == 20
    assert voltage_to_percentage(48.05) == 47
    assert voltage_to_percentage(48.1) == 48
    assert voltage_to_percentage(53.5) == 97
    assert voltage_to_percentage(53.8) == 98
    assert voltage_to_percentage(54.3) == 100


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


def test_rest_soc_uses_symmetric_correction_rate():
    assert soc_rate_limits(0.0, 1.0, 0.2, 0.02, 0.05) == (0.05, 0.05)
    assert soc_rate_limits(-0.8, 1.0, 0.2, 0.02, 0.05) == (0.05, 0.05)
    assert soc_rate_limits(-3.0, 1.0, 0.2, 0.02, 0.05) == (0.2, 0.02)
    assert soc_rate_limits(3.0, 1.0, 0.2, 0.02, 0.05) == (0.2, 0.02)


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
