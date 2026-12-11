#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import json
import math
import os
import threading
import time

import rclpy
import serial
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Int16
from std_srvs.srv import Trigger

from custom_msgs.srv import ChargeControl


def crc16_modbus(data: bytes) -> bytes:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte & 0xFF
        for _ in range(8):
            if crc & 0x0001:
                crc >>= 1
                crc ^= 0xA001
            else:
                crc >>= 1
    return bytes([crc & 0xFF, (crc >> 8) & 0xFF])


def format_hex(data: bytes) -> str:
    """Format a serial response as an uppercase hexadecimal byte string."""
    return data.hex(' ').upper()


def is_write_multiple_response(response: bytes, request: bytes) -> bool:
    """Validate the 0x10 response for the start/stop charging command."""
    return (
        len(response) == 8
        and response[:6] == request[:6]
        and crc16_modbus(response[:6]) == response[6:]
    )


def bms_checksum(data: bytes) -> int:
    """Return the two's-complement checksum used by the DD BMS protocol."""
    return (-sum(data)) & 0xFFFF


def voltage_to_percentage(voltage: float) -> int:
    """Estimate 13-series ternary lithium SOC from pack voltage.

    Standard 13-series NCM rest OCV (3.60 V nominal cell, 25 C):
    39.0 V (3.00 V/cell) = 0 % and 54.6 V (4.20 V/cell) = 100 %.
    The program keeps its 20 % low-battery threshold unchanged
    (auto_cleaning_low_battery_threshold = 20.0), which maps to
    46.54 V (3.58 V/cell) on this curve.

    Do not normalize the table to 42.9 V = 0 %: that compressed the
    39.0-46.5 V range into the bottom 20 % and left usable capacity
    unreleased.
    """
    voltage_table = (39.0, 44.85, 46.54, 47.45, 48.1, 48.75,
                     49.4, 50.18, 51.09, 52.26, 54.6)
    soc_table = (0.0, 10.0, 20.0, 30.0, 40.0, 50.0,
                 60.0, 70.0, 80.0, 90.0, 100.0)

    if voltage >= voltage_table[-1]:
        return 100
    if voltage <= voltage_table[0]:
        return 0

    for index in range(len(voltage_table) - 1):
        low, high = voltage_table[index], voltage_table[index + 1]
        if low <= voltage <= high:
            soc = soc_table[index] + (
                (voltage - low) * (soc_table[index + 1] - soc_table[index])
                / (high - low)
            )
            return int(round(soc))
    return 0


def smooth_soc_estimate(previous_soc, target_soc: float, elapsed: float,
                        time_constant: float, max_rate: float,
                        max_down_rate: float | None = None) -> float:
    """Move SOC toward the voltage estimate with filtering and rate limiting."""
    if previous_soc is None:
        return float(target_soc)
    if elapsed <= 0.0:
        return float(previous_soc)

    alpha = min(1.0, elapsed / max(time_constant, 0.001))
    filtered_delta = (target_soc - previous_soc) * alpha
    rate = max_rate
    if filtered_delta < 0.0 and max_down_rate is not None:
        rate = max_down_rate
    max_delta = max(0.0, rate) * elapsed
    filtered_delta = max(-max_delta, min(max_delta, filtered_delta))
    return float(previous_soc + filtered_delta)


def soc_rate_limits(current: float, rest_current: float, max_rate: float,
                    max_down_rate: float, rest_rate: float):
    """返回 SOC 向上/向下追向电压查表值的速率（%/s）。

    向下速率默认不再限制（`battery_soc_max_down_rate=20.0`），SOC 直接反映
    电压换算结果；2026-12-11 现场显示 32% 而电压查表为 20.4%，就是被
    “向下 0.02%/s” 的修正速率拖住了 11 个点。静置时只加快向上回正。
    """
    if abs(current) <= max(rest_current, 0.0):
        return max(rest_rate, 0.0), max_down_rate
    return max_rate, max_down_rate


def soc_state_is_fresh(stamp: float, now: float, max_age: float) -> bool:
    """判断持久化的 SOC 是否足够新，可用于重启恢复。"""
    if max_age <= 0.0:
        return False
    age = now - stamp
    return 0.0 <= age <= max_age


def should_hold_soc_for_discharge(current: float, hold_current: float) -> bool:
    """大电流放电时端电压主要反映内阻压降与极化，暂停电压法 SOC 更新。

    `hold_current <= 0` 表示关闭冻结：内阻补偿已经抵消负载压降，SOC 应
    继续跟随电压查表值（2026-12-11 现场 -4A 时显示 32%、查表仅 20.4%）。
    """
    if hold_current <= 0.0:
        return False
    return current < -hold_current


def parse_bms_response(data: bytes):
    """Parse a C-compatible DD 03 BMS response into the published fields."""
    if len(data) < 7 or data[0:3] != bytes((0xDD, 0x03, 0x00)):
        return None
    data_len = data[3]
    frame_len = 7 + data_len
    if data_len < 25 or len(data) < frame_len or data[frame_len - 1] != 0x77:
        return None
    checksum = (data[4 + data_len] << 8) | data[5 + data_len]
    if bms_checksum(data[2:4 + data_len]) != checksum:
        return None

    raw_voltage = (data[4] << 8) | data[5]
    raw_current = (data[6] << 8) | data[7]
    if raw_current & 0x8000:
        raw_current -= 0x10000
    raw_temperature = (data[27] << 8) | data[28]
    return {
        'capacity_percent': float(voltage_to_percentage(raw_voltage * 0.01)),
        'total_current': raw_current * 0.01,
        'total_voltage': raw_voltage * 0.01,
        'temperature': (raw_temperature - 2731) * 0.1,
    }


FAULT_CODE_MAP = {
    0x00: "无故障",  # 修复 KeyError:0
    0x01: "预留",
    0x02: "恒流区输出过流保护",
    0x03: "恒流区输出欠流保护",
    0x04: "VRECT过压硬件保护（全程）",
    0x05: "VRECT欠压软件保护",
    0x06: "输出过压软件保护",
    0x07: "电池异常保护，电池电压不在正常区间",
    0x08: "接收端过温保护",
    0x09: "接收端满充保护",
    0x0A: "接收端零距离启动软件保护(开继电器之前)",
    0x0B: "接收端远距离启动软件保护(开继电器之前)",
    0x0C: "预留",
    0x0D: "接收端过温不启动保护",
    0x0E: "输出过压硬件保护",
    0x0F: "接收端短路保护",
    0x10: "接收端VRECT稳压失败保护",
    0x11: "事中FOD保护",
    0x12: "接收端自动配对失败",
    0x13: "接收端远距离启动软件保护",
    0x14: "拨号无响应保护",
    0x15: "拨号启动失败保护",
    0x16: "预充区输出过流保护",
    0x17: "预充区输出欠流保护",
    0x18: "VRECT欠压硬件保护(开继电器之前)",
    0x19: "接收端欠温保护",
    0x1A: "抛负载保护",
    0x1B: "电池故障保护（BMS）",
    0x1C: "电池满充保护（BMS）",
    0x1D: "空载启动保护",
    0x1E: "预留",
    0x1F: "VRECT过压硬件保护(开继电器之后)",
    0x20: "VRECT欠压硬件保护(开继电器之后)",
    0x21: "接收端远距离启动软件保护(开继电器之前)",
    0x22: "接收端欠温不启动",
    0x23: "进恒压区保护",
    0x24: "模拟pin配地址失败保护",
    0x25: "Vrect过压软件保护（全程）",
    0x26: "接收端模拟PIN未收到地址保护",
}


class Charging485Node(Node):
    def __init__(self):
        super().__init__('charging_485_node')

        self.declare_parameter('serial_port', '/dev/battery_charging')
        self.declare_parameter('charge_baud_rate', 19200)
        self.declare_parameter('battery_baud_rate', 9600)
        self.declare_parameter('slave_addr', 0x02)
        self.declare_parameter('battery_addr', 0x01)
        self.declare_parameter('timeout', 0.5)
        self.declare_parameter('battery_timeout', 0.2)
        self.declare_parameter('battery_base_poll_interval', 1.0)
        self.declare_parameter('battery_temp_poll_interval', 2.0)
        self.declare_parameter('charge_poll_interval', 5.0)
        # 2026-12-07 运行日志的放电电流阶跃估算约 0.10~0.13Ω；充电阶跃含极化，取 0.13Ω。
        self.declare_parameter('battery_internal_resistance', 0.13)
        # SOC 直接反映电压查表值：不做时间常数滤波，向下不限速，关闭大电流冻结。
        # 2026-12-11 现场带载 46.06V/-4A 时显示 32%，电压查表仅 20.4%。
        self.declare_parameter('battery_soc_filter_time_constant', 0.0)
        self.declare_parameter('battery_soc_max_rate', 0.2)
        self.declare_parameter('battery_soc_max_down_rate', 20.0)
        self.declare_parameter('battery_soc_hold_current', 0.0)
        # 接近静置时用同一速率双向校正，避免电量长期滞后于开路电压。
        self.declare_parameter('battery_soc_rest_current', 1.0)
        self.declare_parameter('battery_soc_rest_rate', 0.05)
        # 重启恢复：状态文件足够新才恢复，避免长时间停机后沿用旧 SOC。
        self.declare_parameter('battery_soc_state_file', '~/.ros/battery_soc_state.json')
        self.declare_parameter('battery_soc_state_max_age', 600.0)
        self.declare_parameter('battery_soc_save_interval', 5.0)

        self.serial_port = self.get_parameter('serial_port').value
        self.charge_baud_rate = self.get_parameter('charge_baud_rate').value
        self.battery_baud_rate = self.get_parameter('battery_baud_rate').value
        self.slave_addr = self.get_parameter('slave_addr').value
        self.battery_addr = self.get_parameter('battery_addr').value
        self.timeout = self.get_parameter('timeout').value
        self.battery_timeout = self.get_parameter('battery_timeout').value
        self.battery_base_poll_interval = self.get_parameter('battery_base_poll_interval').value
        self.battery_temp_poll_interval = self.get_parameter('battery_temp_poll_interval').value
        self.charge_poll_interval = self.get_parameter('charge_poll_interval').value
        self.battery_internal_resistance = self.get_parameter('battery_internal_resistance').value
        self.battery_soc_filter_time_constant = self.get_parameter(
            'battery_soc_filter_time_constant').value
        self.battery_soc_max_rate = self.get_parameter('battery_soc_max_rate').value
        self.battery_soc_max_down_rate = self.get_parameter('battery_soc_max_down_rate').value
        self.battery_soc_hold_current = self.get_parameter('battery_soc_hold_current').value
        self.battery_soc_rest_current = self.get_parameter('battery_soc_rest_current').value
        self.battery_soc_rest_rate = self.get_parameter('battery_soc_rest_rate').value
        self.battery_soc_state_file = os.path.expanduser(
            self.get_parameter('battery_soc_state_file').value)
        self.battery_soc_state_max_age = self.get_parameter(
            'battery_soc_state_max_age').value
        self.battery_soc_save_interval = self.get_parameter(
            'battery_soc_save_interval').value

        self.THREE_BYTE_ADDR = [0x10, 0x03, 0x64]

        self.ser = None
        self.mutex = threading.Lock()
        self.current_baudrate = None
        self.battery_buffer = bytearray()
        self.latest_battery_temp = 0.0
        self.last_fault_code = 0
        self.last_charge_poll = 0.0
        self.last_battery_base_poll = 0.0
        self.last_battery_temp_poll = 0.0
        self.filtered_battery_soc = None
        self.last_battery_soc_time = None
        self.last_soc_state_save_time = 0.0
        self.last_saved_soc = None
        self.soc_state_warning_logged = False
        self.filtered_battery_soc = self._load_soc_state()

        self.battery_base_cmd = bytes.fromhex("DD A5 03 00 FF FD 77")
        self.volt_curr_pub = self.create_publisher(Float32MultiArray, 'charging_volt_curr', 10)
        self.fault_code_pub = self.create_publisher(Int16, 'charging_fault_code', 10)
        self.battery_pub = self.create_publisher(Float32MultiArray, '/battery_data', 10)

        self.srv_start_charge = self.create_service(ChargeControl, 'start_charging', self._start_charge_cb)
        self.srv_stop_charge = self.create_service(ChargeControl, 'stop_charging', self._stop_charge_cb)
        self.srv_query_volt_curr = self.create_service(Trigger, 'query_volt_curr', self._query_volt_curr_cb)
        self.srv_query_fault = self.create_service(Trigger, 'query_fault_code', self._query_fault_code_cb)

        self._init_serial(self.charge_baud_rate)
        self.timer = self.create_timer(0.2, self._poll_bus)

        self.get_logger().info(
            f"Shared bus enabled on {self.serial_port}, charge_baud={self.charge_baud_rate}, battery_baud={self.battery_baud_rate}"
        )

    def _init_serial(self, baudrate: int):
        try:
            with self.mutex:
                if self.ser and self.ser.is_open:
                    self.ser.close()
                self.ser = serial.Serial(
                    port=self.serial_port,
                    baudrate=baudrate,
                    bytesize=serial.EIGHTBITS,
                    parity=serial.PARITY_NONE,
                    stopbits=serial.STOPBITS_ONE,
                    timeout=self.timeout,
                    write_timeout=self.timeout,
                )
                self.current_baudrate = baudrate
                self.battery_buffer.clear()
        except serial.SerialException as exc:
            self.get_logger().error(f"Serial init failed: {exc}")
            self.ser = None

    def _switch_baudrate(self, baudrate: int, timeout: float | None = None):
        if self.current_baudrate == baudrate and self.ser and self.ser.is_open:
            return True

        target_timeout = self.timeout if timeout is None else timeout
        try:
            with self.mutex:
                if self.ser and self.ser.is_open:
                    self.ser.close()
                self.ser = serial.Serial(
                    port=self.serial_port,
                    baudrate=baudrate,
                    bytesize=serial.EIGHTBITS,
                    parity=serial.PARITY_NONE,
                    stopbits=serial.STOPBITS_ONE,
                    timeout=target_timeout,
                    write_timeout=target_timeout,
                )
                self.current_baudrate = baudrate
                self.battery_buffer.clear()
            time.sleep(0.01)
            return True
        except serial.SerialException as exc:
            self.get_logger().error(f"Switch baudrate to {baudrate} failed: {exc}")
            self.ser = None
            return False

    def _send_raw(self, payload: bytes, read_size: int, baudrate: int, timeout: float | None = None) -> bytes:
        if not self._switch_baudrate(baudrate, timeout=timeout):
            return b''
        try:
            with self.mutex:
                self.ser.reset_input_buffer()
                self.ser.write(payload)
                return self.ser.read(read_size)
        except Exception as exc:
            self.get_logger().error(f"Serial transaction failed: {exc}")
            self.ser = None
            return b''

    def _send_charge_cmd(self, cmd: list, read_size: int = 16) -> bytes:
        payload = bytes(cmd) + crc16_modbus(bytes(cmd))
        return self._send_raw(
            payload,
            read_size=read_size,
            baudrate=self.charge_baud_rate,
            timeout=self.timeout,
        )

    def _send_battery_cmd(self, payload: bytes):
        if not self._switch_baudrate(self.battery_baud_rate, timeout=self.battery_timeout):
            return False
        try:
            with self.mutex:
                self.ser.write(payload)
            return True
        except Exception as exc:
            self.get_logger().error(f"Battery write failed: {exc}")
            self.ser = None
            return False

    def _read_battery_frames(self):
        if not self.ser or not self.ser.is_open:
            return
        try:
            with self.mutex:
                waiting = self.ser.in_waiting
                if waiting > 0:
                    self.battery_buffer += self.ser.read(min(waiting, 1024))
        except Exception as exc:
            self.get_logger().error(f"Battery read failed: {exc}")
            self.ser = None

        self._process_battery_buffer()

    def _process_battery_buffer(self):
        while len(self.battery_buffer) >= 4:
            if self.battery_buffer[0] != 0xDD:
                del self.battery_buffer[0]
                continue

            if self.battery_buffer[1:3] != bytes((0x03, 0x00)):
                del self.battery_buffer[0]
                continue
            frame_length = 7 + self.battery_buffer[3]

            if len(self.battery_buffer) < frame_length:
                return

            frame = bytes(self.battery_buffer[:frame_length])
            del self.battery_buffer[:frame_length]

            battery_data = parse_bms_response(frame)
            if battery_data:
                self._publish_battery_data(battery_data)

    def _parse_battery_base_response(self, data: bytes):
        return parse_bms_response(data)

    def _load_soc_state(self):
        path = self.battery_soc_state_file
        try:
            with open(path, 'r', encoding='utf-8') as handle:
                state = json.load(handle)
            soc = float(state['soc'])
            stamp = float(state['stamp'])
        except FileNotFoundError:
            return None
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self.get_logger().warning(f"忽略无效电池 SOC 状态文件 {path}: {exc}")
            return None
        if not math.isfinite(soc) or not 0.0 <= soc <= 100.0:
            return None
        now = time.time()
        if not soc_state_is_fresh(stamp, now, self.battery_soc_state_max_age):
            return None
        self.get_logger().info(
            f"恢复上次电池 SOC {soc:.1f}%（状态文件 {path}，年龄 {now - stamp:.1f}s）"
        )
        return soc

    def _save_soc_state(self, soc, now_wall):
        try:
            soc_value = float(soc)
        except (TypeError, ValueError):
            return
        if not math.isfinite(soc_value):
            return
        should_save = (
            now_wall - self.last_soc_state_save_time >= self.battery_soc_save_interval
        )
        if not should_save and self.last_saved_soc is not None:
            should_save = abs(soc_value - self.last_saved_soc) >= 0.5
        if not should_save:
            return

        path = self.battery_soc_state_file
        tmp_path = f"{path}.tmp"
        state = {'soc': round(soc_value, 3), 'stamp': now_wall}
        try:
            directory = os.path.dirname(path)
            if directory:
                os.makedirs(directory, exist_ok=True)
            with open(tmp_path, 'w', encoding='utf-8') as handle:
                json.dump(state, handle)
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(tmp_path, path)
            self.last_soc_state_save_time = now_wall
            self.last_saved_soc = soc_value
        except OSError as exc:
            if not self.soc_state_warning_logged:
                self.get_logger().warning(f"保存电池 SOC 状态失败: {exc}")
                self.soc_state_warning_logged = True

    def _estimate_battery_soc(self, battery_data):
        now = time.monotonic()
        current = battery_data['total_current']
        if should_hold_soc_for_discharge(current, self.battery_soc_hold_current):
            # 大电流放电的端电压跌落不代表剩余电量，保持上一估算值；
            # 刷新时间基准，避免停载后按累计时长一次性大幅回落。
            if self.filtered_battery_soc is None:
                corrected_voltage = (
                    battery_data['total_voltage']
                    - current * self.battery_internal_resistance
                )
                self.filtered_battery_soc = float(
                    voltage_to_percentage(corrected_voltage)
                )
            self.last_battery_soc_time = now
            battery_data['capacity_percent'] = round(self.filtered_battery_soc, 1)
            self._save_soc_state(self.filtered_battery_soc, time.time())
            return

        corrected_voltage = (
            battery_data['total_voltage']
            - current * self.battery_internal_resistance
        )
        target_soc = voltage_to_percentage(corrected_voltage)
        elapsed = 0.0 if self.last_battery_soc_time is None else now - self.last_battery_soc_time
        max_rate, max_down_rate = soc_rate_limits(
            current,
            self.battery_soc_rest_current,
            self.battery_soc_max_rate,
            self.battery_soc_max_down_rate,
            self.battery_soc_rest_rate,
        )
        self.filtered_battery_soc = smooth_soc_estimate(
            self.filtered_battery_soc,
            target_soc,
            elapsed,
            self.battery_soc_filter_time_constant,
            max_rate,
            max_down_rate,
        )
        self.last_battery_soc_time = now
        battery_data['capacity_percent'] = round(self.filtered_battery_soc, 1)
        self._save_soc_state(self.filtered_battery_soc, time.time())

    def _publish_battery_data(self, battery_data):
        self._estimate_battery_soc(battery_data)
        msg = Float32MultiArray()
        msg.data = [
            battery_data['capacity_percent'],
            battery_data['total_current'],
            battery_data['total_voltage'],
            battery_data['temperature'],
        ]
        self.battery_pub.publish(msg)

    def _parse_volt_curr(self, resp: bytes) -> tuple[float, float]:
        volt, curr = 0.0, 0.0
        if len(resp) >= 8 and resp[0] == self.slave_addr and resp[1] == 0x03 and resp[2] == 0x04:
            if crc16_modbus(resp[:-2]) == resp[-2:]:
                volt = ((resp[3] << 8) | resp[4]) * 0.01
                curr = ((resp[5] << 8) | resp[6]) * 0.01
        return volt, curr

    def _parse_fault_code(self, resp: bytes) -> tuple[int, str]:
        fault_code = 0
        fault_msg = FAULT_CODE_MAP.get(0, "No fault")
        if len(resp) >= 7 and resp[0] == self.slave_addr and resp[1] == 0x03 and resp[2] == 0x02:
            if crc16_modbus(resp[:-2]) == resp[-2:]:
                fault_code = (resp[3] << 8) | resp[4]
                fault_msg = FAULT_CODE_MAP.get(fault_code, f"Unknown fault code: 0x{fault_code:04X}")
                self.last_fault_code = fault_code
        return fault_code, fault_msg

    def _poll_bus(self):
        now = self.get_clock().now().nanoseconds / 1e9

        if now - self.last_charge_poll >= self.charge_poll_interval:
            cmd_volt_curr = [self.slave_addr, 0x03, 0x00, 0x01, 0x00, 0x02]
            volt, curr = self._parse_volt_curr(self._send_charge_cmd(cmd_volt_curr))
            volt_msg = Float32MultiArray()
            volt_msg.data = [volt, curr]
            self.volt_curr_pub.publish(volt_msg)

            cmd_fault = [self.slave_addr, 0x03, 0x00, 0x05, 0x00, 0x01]
            fault_code, _ = self._parse_fault_code(self._send_charge_cmd(cmd_fault))
            fault_msg = Int16()
            fault_msg.data = fault_code
            self.fault_code_pub.publish(fault_msg)
            self.last_charge_poll = now

        if now - self.last_battery_base_poll >= self.battery_base_poll_interval:
            if self._send_battery_cmd(self.battery_base_cmd):
                time.sleep(0.05)
                self._read_battery_frames()
            self.last_battery_base_poll = now

        self._read_battery_frames()

    def _start_charge_cb(self, req, res):
        try:
            cmd = [
                self.slave_addr, 0x10, 0x30, 0x01,
                0x00, 0x02, 0x04,
                *self.THREE_BYTE_ADDR,
                0xB1,
            ]
            resp = b''
            for attempt in range(3):
                resp = self._send_charge_cmd(cmd, read_size=8)
                if is_write_multiple_response(resp, bytes(cmd)):
                    res.success = True
                    res.message = f"Start charging command sent successfully, resp={format_hex(resp)}"
                    return res
                if attempt < 2:
                    time.sleep(0.15)
            res.success = False
            res.message = f"Start charging failed, resp={format_hex(resp)}"
        except Exception as exc:
            res.success = False
            res.message = f"Start charging error: {exc}"
        return res

    def _stop_charge_cb(self, req, res):
        try:
            cmd = [
                self.slave_addr, 0x10, 0x30, 0x01,
                0x00, 0x02, 0x04,
                *self.THREE_BYTE_ADDR,
                0xB2,
            ]
            resp = b''
            for attempt in range(3):
                resp = self._send_charge_cmd(cmd, read_size=8)
                if is_write_multiple_response(resp, bytes(cmd)):
                    res.success = True
                    res.message = f"Stop charging command sent successfully, resp={format_hex(resp)}"
                    return res
                if attempt < 2:
                    time.sleep(0.15)
            res.success = False
            res.message = f"Stop charging failed, resp={format_hex(resp)}"
        except Exception as exc:
            res.success = False
            res.message = f"Stop charging error: {exc}"
        return res

    def _query_volt_curr_cb(self, req, res):
        cmd = [self.slave_addr, 0x03, 0x00, 0x01, 0x00, 0x02]
        volt, curr = self._parse_volt_curr(self._send_charge_cmd(cmd))
        if volt > 0 or curr > 0:
            res.success = True
            res.message = f"Voltage/current query success | {volt:.1f}V | {curr:.2f}A"
        else:
            res.success = False
            res.message = "Voltage/current query failed"
        return res

    def _query_fault_code_cb(self, req, res):
        cmd = [self.slave_addr, 0x03, 0x00, 0x05, 0x00, 0x01]
        fault_code, fault_msg = self._parse_fault_code(self._send_charge_cmd(cmd))
        res.success = True
        res.message = f"Fault query success | 0x{fault_code:04X} | {fault_msg}"
        return res

    def destroy_node(self):
        with self.mutex:
            if self.ser and self.ser.is_open:
                self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Charging485Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
