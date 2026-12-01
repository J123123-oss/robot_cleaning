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
    build_battery_msg_data,
    crc16_modbus,
    format_hex,
    is_write_multiple_response,
    parse_bms_response,
    smooth_soc_estimate,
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
        'remaining_ah': 0.0,
        'nominal_ah': 0.0,
        'cycles': 0,
        'protection': 0,
        'bms_rsoc': 78,
        'fet': 0,
        'cell_count': 0,
        'temperatures': [],
    }


def make_full_frame():
    payload = bytearray(29)
    payload[0:2] = (0x14, 0xB4)  # 53.00 V
    payload[2:4] = (0x01, 0xF4)  # +5.00 A (charging)
    payload[4:6] = (0x0F, 0xA0)  # 40.00 Ah remaining
    payload[6:8] = (0x13, 0x88)  # 50.00 Ah nominal
    payload[8:10] = (0x00, 0x2A)  # 42 cycles
    payload[16:18] = (0x00, 0x04)  # protection bit2
    payload[19] = 80
    payload[20] = 0x03
    payload[21] = 13
    payload[22] = 3
    payload[23:25] = (0x0B, 0x9E)  # 24.3 C
    payload[25:27] = (0x0B, 0xA8)  # 25.3 C
    payload[27:29] = (0x0B, 0xB2)  # 26.3 C
    frame = bytearray((0xDD, 0x03, 0x00, len(payload))) + payload
    checksum = bms_checksum(frame[2:])
    frame += bytes((checksum >> 8, checksum & 0xFF, 0x77))
    return bytes(frame)


def test_parse_bms_extended_fields_and_msg_layout():
    result = parse_bms_response(make_full_frame())
    assert result['remaining_ah'] == 40.0
    assert result['nominal_ah'] == 50.0
    assert result['cycles'] == 42
    assert result['protection'] == 4
    assert result['bms_rsoc'] == 80
    assert result['fet'] == 3
    assert result['cell_count'] == 13
    assert result['temperatures'] == [24.3, 25.3, 26.3]

    data = build_battery_msg_data(result)
    assert data[1:3] == [5.0, 53.0]
    assert data[4:11] == [80.0, 40.0, 50.0, 42.0, 4.0, 3.0, 13.0]
    assert data[11:] == [24.3, 25.3, 26.3]


def test_parse_c_protocol_rejects_bad_checksum():
    frame = bytearray(make_frame())
    frame[-3] ^= 0x01
    assert parse_bms_response(bytes(frame)) is None


def test_voltage_to_percentage_uses_c_curve_boundaries():
    assert voltage_to_percentage(42.9) == 0
    assert voltage_to_percentage(48.1) == 30
    assert voltage_to_percentage(54.3) == 100


def test_smooth_soc_estimate_limits_runtime_voltage_jumps():
    assert smooth_soc_estimate(None, 80.0, 1.0, 30.0, 0.2) == 80.0
    assert smooth_soc_estimate(50.0, 100.0, 1.0, 30.0, 0.2) == 50.2
    assert smooth_soc_estimate(50.0, 100.0, 30.0, 30.0, 0.2) == 56.0


def test_write_response_is_crc_checked_and_formatted_as_hex():
    request = bytes.fromhex('02 10 30 01 00 02 04 10 03 64 B1')
    response_body = request[:6]
    response = response_body + crc16_modbus(response_body)
    assert is_write_multiple_response(response, request)
    assert format_hex(response) == '02 10 30 01 00 02 1F 3B'
    assert not is_write_multiple_response(response[:-1] + b'\x00', request)
