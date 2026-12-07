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
    coulomb_soc_step,
    crc16_modbus,
    format_hex,
    is_write_multiple_response,
    parse_bms_response,
    should_anchor_soc,
    smooth_soc_estimate,
    update_soc_estimate,
    voltage_to_percentage,
)


def make_frame():
    payload = bytearray(25)
    payload[0:2] = (0x14, 0xB4)  # 53.00 V
    payload[2:4] = (0xFF, 0x9C)  # -1.00 A
    payload[6:8] = (0x07, 0xD0)  # 20.00 Ah nominal capacity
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
        'nominal_ah': 20.0,
    }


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


def test_smooth_soc_estimate_slows_downward_movement():
    assert round(smooth_soc_estimate(80.0, 70.0, 1.0, 30.0, 0.2, 0.02), 2) == 79.98
    assert round(smooth_soc_estimate(70.0, 80.0, 1.0, 30.0, 0.2, 0.02), 2) == 70.2


def test_anchor_soc_only_at_low_current():
    assert should_anchor_soc(-1.5, 1.0) is False
    assert should_anchor_soc(-0.5, 1.0) is True
    assert should_anchor_soc(0.0, 1.0) is True
    assert should_anchor_soc(3.0, 1.0) is False


def test_coulomb_soc_step_tracks_discharge_and_charge():
    assert round(coulomb_soc_step(80.0, -4.0, 1.0, 20.0), 4) == 79.9944
    assert round(coulomb_soc_step(40.0, 2.0, 1.0, 20.0), 4) == 40.0028
    assert coulomb_soc_step(50.0, -100.0, 400.0, 20.0) == 0.0
    assert coulomb_soc_step(50.0, 100.0, 400.0, 20.0) == 100.0


def test_coulomb_soc_step_requires_valid_capacity_and_interval():
    assert coulomb_soc_step(50.0, -4.0, 1.0, 0.0) == 50.0
    assert coulomb_soc_step(50.0, -4.0, 0.0, 20.0) == 50.0


def test_high_current_uses_coulomb_and_ignores_voltage_sag():
    soc = update_soc_estimate(
        80.0, -6.0, 49.0, 1.0, 20.0, 1.0, 0.13, 30.0, 0.2, 0.02
    )
    assert round(soc, 4) == 79.9917


def test_low_current_anchors_to_voltage_curve():
    soc = update_soc_estimate(
        80.0, 0.0, 50.7, 1.0, 20.0, 1.0, 0.13, 30.0, 0.2, 0.02
    )
    assert round(soc, 3) == 79.98


def test_without_capacity_voltage_estimate_still_updates():
    soc = update_soc_estimate(
        80.0, -6.0, 49.0, 1.0, 0.0, 1.0, 0.13, 30.0, 0.2, 0.02
    )
    assert round(soc, 3) == 79.98


def test_write_response_is_crc_checked_and_formatted_as_hex():
    request = bytes.fromhex('02 10 30 01 00 02 04 10 03 64 B1')
    response_body = request[:6]
    response = response_body + crc16_modbus(response_body)
    assert is_write_multiple_response(response, request)
    assert format_hex(response) == '02 10 30 01 00 02 1F 3B'
    assert not is_write_multiple_response(response[:-1] + b'\x00', request)
