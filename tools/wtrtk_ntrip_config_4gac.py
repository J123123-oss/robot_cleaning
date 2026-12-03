#!/usr/bin/env python3
"""Configure and inspect the WTRTK-4GAC NTRIP client over AT commands."""

from __future__ import annotations

import argparse
import getpass
import json
import os
import re
import sys
import time
from dataclasses import dataclass

try:
    import serial
    from serial import SerialException
except ImportError as exc:  # pragma: no cover
    raise SystemExit("请先安装 pyserial: python3 -m pip install pyserial") from exc


AT_EOL = b"\r\n"
DEFAULT_TIMEOUT = 0.3
RESPONSE_TIMEOUT = 3.0
COMMAND_RETRIES = 3
CFG_RESPONSE_TIMEOUT = 5.0
MAX_DOMAIN_BYTES = 31
MAX_CORS_BYTES = 31
MAX_MOUNTPOINT_BYTES = 23


@dataclass(frozen=True)
class Config:
    domain: str
    port: int
    username: str
    password: str
    mountpoint: str


def at_command(command: str) -> bytes:
    """Encode one 4GAC AT command with the required CRLF terminator."""
    if "\r" in command or "\n" in command:
        raise ValueError("AT 命令不能包含换行符")
    try:
        return command.encode("ascii") + AT_EOL
    except UnicodeEncodeError as exc:
        raise ValueError("AT 命令只能包含 ASCII 字符") from exc


def _validate_ascii_field(name: str, value: str, maximum: int, *, required: bool = True) -> None:
    if required and not value:
        raise ValueError(f"{name} 不能为空")
    if "\r" in value or "\n" in value:
        raise ValueError(f"{name} 不能包含换行符")
    try:
        length = len(value.encode("ascii"))
    except UnicodeEncodeError as exc:
        raise ValueError(f"{name} 只能包含 ASCII 字符") from exc
    if length > maximum:
        raise ValueError(f"{name} 超过设备限制 {maximum} 字节")


def validate_config(config: Config) -> None:
    _validate_ascii_field("NTRIP 服务器地址", config.domain, MAX_DOMAIN_BYTES)
    _validate_ascii_field("NTRIP 用户名", config.username, MAX_CORS_BYTES)
    _validate_ascii_field("NTRIP 密码", config.password, MAX_CORS_BYTES, required=False)
    _validate_ascii_field("NTRIP 挂载点", config.mountpoint, MAX_MOUNTPOINT_BYTES)
    if "," in config.username:
        raise ValueError("NTRIP 用户名不能包含逗号")
    if len(f"{config.username},{config.password}".encode("ascii")) > MAX_CORS_BYTES:
        raise ValueError(f"NTRIP 账号密码组合超过设备限制 {MAX_CORS_BYTES} 字节")
    if not 1 <= config.port <= 65535:
        raise ValueError("NTRIP 端口必须在 1 到 65535 之间")


def _parse_payload(line: str, prefix: str) -> str:
    if not line.startswith(prefix):
        raise ValueError(f"响应不是 {prefix} 格式: {line!r}")
    return line[len(prefix) :]


def parse_addr_response(line: str) -> tuple[str, int]:
    payload = _parse_payload(line, "+ADDR=")
    domain, separator, port_text = payload.rpartition(",")
    if not separator or not domain:
        raise ValueError(f"+ADDR 响应缺少服务器地址或端口: {line!r}")
    try:
        port = int(port_text)
    except ValueError as exc:
        raise ValueError(f"+ADDR 端口不是整数: {line!r}") from exc
    if not 1 <= port <= 65535:
        raise ValueError(f"+ADDR 端口超出范围: {line!r}")
    return domain, port


def parse_cors_response(line: str) -> tuple[str, str]:
    payload = _parse_payload(line, "+CORS=")
    username, separator, password = payload.partition(",")
    if not separator:
        raise ValueError(f"+CORS 响应缺少账号或密码分隔符: {line!r}")
    return username, password


def parse_mountpoint_response(line: str) -> str:
    mountpoint = _parse_payload(line, "+MP=")
    if not mountpoint:
        raise ValueError("+MP 响应中的挂载点为空")
    return mountpoint


def _response_line(raw: bytes) -> str:
    return raw.decode("ascii", errors="replace").strip("\x00\r\n ")


def read_at_response(
    ser: serial.Serial,
    expected_prefixes: tuple[str, ...],
    timeout: float | None = None,
    *,
    receive_buffer: bytearray | None = None,
    read_size: int | None = None,
) -> str:
    """Scan the mixed binary/text stream until a target AT response is found."""
    serial_timeout = float(getattr(ser, "timeout", DEFAULT_TIMEOUT) or DEFAULT_TIMEOUT)
    response_timeout = max(0.1, timeout) if timeout is not None else max(RESPONSE_TIMEOUT, serial_timeout)
    deadline = time.monotonic() + response_timeout
    received = receive_buffer if receive_buffer is not None else bytearray()
    received_bytes = 0
    handshake_tail = bytearray()
    markers = tuple(prefix.encode("ascii") for prefix in expected_prefixes)
    while time.monotonic() < deadline:
        # Avoid waiting for 64 bytes when the short +CFG reply is already available.
        size = read_size if read_size is not None else min(64, max(1, getattr(ser, "in_waiting", 0)))
        chunk = ser.read(size)
        if not chunk:
            continue
        received_bytes += len(chunk)
        if expected_prefixes == ("+CFG",):
            # 只诊断握手数据，不把 CORS 查询中的账号密码转储到超时日志。
            handshake_tail.extend(chunk)
            del handshake_tail[:-32]
        received.extend(chunk)
        for marker in markers:
            start = received.find(marker)
            if start < 0:
                continue
            line_endings = [
                index for index in (received.find(b"\r", start), received.find(b"\n", start))
                if index >= 0
            ]
            end = min(line_endings) if line_endings else -1
            if end < 0:
                # Some firmware emits the short +CFG echo without a complete
                # line terminator before resuming the binary stream.
                if marker == b"+CFG":
                    print("RX", "+CFG")
                    return "+CFG"
                continue
            line = _response_line(bytes(received[start : end + 1]))
            del received[: end + 1]
            if line == "ERROR" or line.startswith("+ERROR"):
                raise RuntimeError(f"设备返回错误: {line}")
            print("RX", line)
            return line
        # ERROR 不含期望的成功前缀，必须独立检查，否则会被误报为超时。
        error = re.search(rb"(?:^|[\r\n])(\+?ERROR(?:[=:][^\r\n]*)?)[\r\n]", received)
        if error:
            line = _response_line(error.group(1))
            del received[:error.end()]
            raise RuntimeError(f"设备返回错误: {line}")
        if len(received) > 256:
            del received[:-64]
    expected = ", ".join(expected_prefixes)
    diagnostic = ""
    if handshake_tail:
        diagnostic = f"；握手 RX 尾部 HEX: {handshake_tail.hex(' ')}"
    raise RuntimeError(
        f"等待 AT 响应超时（期望: {expected}；本轮接收字节数: {received_bytes}{diagnostic}）"
    )


def send_at(
    ser: serial.Serial | None,
    command: str,
    expected_prefixes: tuple[str, ...],
    dry_run: bool = False,
    *,
    response_timeout: float | None = None,
    retries: int = COMMAND_RETRIES,
    clear_input: bool = True,
    receive_buffer: bytearray | None = None,
) -> str | None:
    print("TX", command)
    if dry_run:
        return None
    assert ser is not None
    packet = at_command(command)
    last_error = None
    for attempt in range(1, retries + 1):
        try:
            if clear_input:
                ser.reset_input_buffer()
                if receive_buffer is not None:
                    receive_buffer.clear()
            ser.write(packet)
            ser.flush()
            return read_at_response(
                ser, expected_prefixes, timeout=response_timeout,
                receive_buffer=receive_buffer,
            )
        except (RuntimeError, SerialException, OSError) as exc:
            last_error = exc
            if attempt < retries:
                print(f"等待响应失败（第 {attempt}/{retries} 次）：{exc}，重试")
                time.sleep(0.25 * attempt)
    assert last_error is not None
    raise last_error


def enter_config(
    ser: serial.Serial | None, dry_run: bool = False, *,
    cfg_timeout: float = CFG_RESPONSE_TIMEOUT,
) -> None:
    # 先退出可能残留的配置会话，避免设备已在配置模式时不再回复 +CFG。
    exit_config(ser, dry_run)
    if dry_run:
        send_at(ser, "AT+CFG", ("+CFG",), dry_run)
        return
    time.sleep(0.5)
    # 未确认进入配置模式前，禁止发送查询、写入或保存命令。
    first_attempt = True
    # +CFG 可能跨越两次短等待窗口；重发命令时保留未解析的串口数据。
    receive_buffer = bytearray()
    print(f"等待 +CFG 确认，每次最多 {cfg_timeout:g} 秒，超时后重发（Ctrl+C 退出）。", flush=True)
    while True:
        try:
            send_at(ser, "AT+CFG", ("+CFG",), False,
                    response_timeout=cfg_timeout, retries=1, clear_input=first_attempt,
                    receive_buffer=receive_buffer)
            # 给固件留出切换模式的时间，再允许后续查询或写入。
            time.sleep(0.2)
            return
        except RuntimeError as exc:
            print(f"尚未收到 +CFG，继续尝试进入配置模式（Ctrl+C 退出）：{exc}", flush=True)
            first_attempt = False


def exit_config(ser: serial.Serial | None, dry_run: bool = False) -> None:
    print("TX", "AT+EXIT")
    if dry_run:
        return
    assert ser is not None
    try:
        ser.reset_input_buffer()
        ser.write(at_command("AT+EXIT"))
        ser.flush()
    except (SerialException, OSError) as exc:
        # NETRESET/RESET may already have disconnected the USB serial device.
        print(f"AT+EXIT 未发送（设备可能正在重启）：{exc}")
    # 4GAC exits directly into the normal WTRAW/NMEA stream and does not
    # return a dedicated +EXIT line.


def open_serial(port_device: str, baud: int, *, prepare_4ga: bool = False) -> serial.Serial:
    """Optionally reproduce the observed 4GA recovery session before opening."""
    if prepare_4ga:
        print("执行兼容预处理：460800 下查询 CFG、ADDR，退出并关闭后切回目标波特率。", flush=True)
        # 现场验证的是完整 4GA 查询会话，而非单纯切换波特率。
        # 不在此会话发送配置写入、保存或复位命令。
        with serial.Serial(port_device, 460800, timeout=3.0, write_timeout=1) as preparation_port:
            try:
                for command, expected in (
                    ("AT+CFG", ("+CFG",)),
                    ("AT+ADDR?", ("+ADDR=",)),
                ):
                    print("预处理 TX", command, flush=True)
                    preparation_port.reset_input_buffer()
                    preparation_port.write(at_command(command))
                    preparation_port.flush()
                    try:
                        read_at_response(preparation_port, expected, timeout=3.0, read_size=64)
                    except RuntimeError:
                        # 原 4GA 流程在这两项查询超时后仍发送 EXIT 并关闭串口。
                        print(f"预处理 {command} 未获确认，继续完成查询会话。", flush=True)
            finally:
                exit_config(preparation_port)
    print(f"打开配置串口：{port_device}，波特率 {baud}", flush=True)
    return serial.Serial(port_device, baud, timeout=DEFAULT_TIMEOUT, write_timeout=1)


def read_config(
    ser: serial.Serial, *, cfg_timeout: float = CFG_RESPONSE_TIMEOUT,
) -> dict[str, str | int]:
    try:
        enter_config(ser, cfg_timeout=cfg_timeout)
        addr_line = send_at(ser, "AT+ADDR?", ("+ADDR=",))
        cors_line = send_at(ser, "AT+CORS?", ("+CORS=",))
        mountpoint_line = send_at(ser, "AT+MP?", ("+MP=",))
        assert addr_line is not None
        assert cors_line is not None
        assert mountpoint_line is not None
        domain, port = parse_addr_response(addr_line)
        username, password = parse_cors_response(cors_line)
        mountpoint = parse_mountpoint_response(mountpoint_line)
        return {
            "domain": domain,
            "port": port,
            "username": username,
            "password": password,
            "mountpoint": mountpoint,
        }
    finally:
        exit_config(ser)


def backup_config(
    ser: serial.Serial, path: str, *, cfg_timeout: float = CFG_RESPONSE_TIMEOUT,
) -> None:
    values = read_config(ser, cfg_timeout=cfg_timeout)
    with open(path, "w", encoding="utf-8") as output:
        json.dump(values, output, ensure_ascii=False, indent=2)
        output.write("\n")
    try:
        os.chmod(path, 0o600)
    except OSError:
        pass
    print(f"当前配置已保存到 {path}")


def configure(
    ser: serial.Serial | None, config: Config, dry_run: bool, *,
    cfg_timeout: float = CFG_RESPONSE_TIMEOUT,
) -> None:
    validate_config(config)
    try:
        enter_config(ser, dry_run, cfg_timeout=cfg_timeout)
        send_at(ser, f"AT+ADDR={config.domain},{config.port}", ("+ADDR=",), dry_run)
        send_at(ser, f"AT+CORS={config.username},{config.password}", ("+CORS=",), dry_run)
        send_at(ser, f"AT+MP={config.mountpoint}", ("+MP=",), dry_run)
        send_at(ser, "AT+SAVE", ("SAVE", "+SAVE", "OK"), dry_run)
        try:
            send_at(ser, "AT+NETRESET", ("+NETRESET", "NETRESET"), dry_run)
        except (RuntimeError, SerialException, OSError) as exc:
            if dry_run:
                raise
            print(f"警告：AT+NETRESET 未返回回显，设备可能正在重启：{exc}")
        try:
            send_at(ser, "AT+RESET", ("+RESET", "RESET"), dry_run)
        except (RuntimeError, SerialException, OSError) as exc:
            # RESET may reboot the modem before it can emit its acknowledgement.
            if dry_run:
                raise
            print(f"警告：AT+RESET 未返回回显，继续退出配置模式：{exc}")
    finally:
        exit_config(ser, dry_run)


def reset_device(ser: serial.Serial | None, dry_run: bool, *, cfg_timeout: float) -> None:
    """Enter configuration mode and reset the WTRTK modem without changing NTRIP settings."""
    try:
        enter_config(ser, dry_run, cfg_timeout=cfg_timeout)
        try:
            send_at(ser, "AT+RESET", ("+RESET", "RESET"), dry_run)
        except (RuntimeError, SerialException, OSError) as exc:
            if dry_run:
                raise
            print(f"警告：AT+RESET 未返回回显，设备可能已开始重启：{exc}")
    finally:
        exit_config(ser, dry_run)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="配置 WTRTK-4GAC 的 NTRIP 客户端")
    parser.add_argument("--port-device", default="/dev/WTRTK")
    parser.add_argument("--baud", type=int, default=230400)
    parser.add_argument(
        "--prepare-4ga", action="store_true",
        help="先以 460800 执行 4GA CFG/ADDR 查询和 EXIT，再关闭并按 --baud 打开；用于现场兼容恢复",
    )
    parser.add_argument(
        "--cfg-timeout", type=float, default=CFG_RESPONSE_TIMEOUT,
        help="每次发送 AT+CFG 后持续读取响应的秒数，超时才重发（默认 5）",
    )
    parser.add_argument("--domain", help="NTRIP 服务器域名或 IP")
    parser.add_argument("--ntrip-port", type=int)
    parser.add_argument("--username")
    parser.add_argument("--password")
    parser.add_argument("--mountpoint")
    parser.add_argument("--apply", action="store_true", help="实际写入；缺省为 dry-run")
    parser.add_argument("--dry-run", action="store_true", help="仅打印 AT 命令（默认行为）")
    parser.add_argument("--backup", help="通过 AT 查询当前 NTRIP 配置并保存为 JSON")
    parser.add_argument("--restore", help="从 JSON 读取 NTRIP 配置并写入设备")
    parser.add_argument("--reset-only", action="store_true", help="仅进入AT+CFG并发送AT+RESET")
    args = parser.parse_args()
    if not 0 < args.cfg_timeout < float("inf"):
        parser.error("--cfg-timeout 必须是大于 0 的有限秒数")
    if args.reset_only and (args.backup or args.restore):
        parser.error("--reset-only不能与--backup或--restore同时使用")
    if args.reset_only:
        return args
    if args.backup is None and args.restore is None:
        missing = [
            option
            for option, value in (
                ("--domain", args.domain),
                ("--ntrip-port", args.ntrip_port),
                ("--username", args.username),
                ("--mountpoint", args.mountpoint),
            )
            if value is None
        ]
        if missing:
            parser.error(f"the following arguments are required: {', '.join(missing)}")
    return args


def main() -> int:
    args = parse_args()
    if args.reset_only:
        try:
            with open_serial(args.port_device, args.baud, prepare_4ga=args.prepare_4ga) as ser:
                reset_device(ser, False, cfg_timeout=args.cfg_timeout)
        except (SerialException, OSError, RuntimeError, ValueError) as exc:
            print(f"WTRTK重启失败: {exc}", file=sys.stderr)
            return 2
        print("WTRTK已发送AT+RESET。")
        return 0
    if args.backup:
        try:
            with open_serial(args.port_device, args.baud, prepare_4ga=args.prepare_4ga) as ser:
                backup_config(ser, args.backup, cfg_timeout=args.cfg_timeout)
        except (SerialException, OSError, RuntimeError, ValueError) as exc:
            print(f"备份失败: {exc}", file=sys.stderr)
            return 2
        return 0

    if args.restore:
        try:
            with open(args.restore, encoding="utf-8") as input_file:
                saved = json.load(input_file)
            config = Config(
                saved["domain"], int(saved["port"]), saved["username"],
                saved["password"], saved["mountpoint"]
            )
            validate_config(config)
        except (OSError, KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
            print(f"恢复文件无效: {exc}", file=sys.stderr)
            return 2
    else:
        password = args.password if args.password is not None else getpass.getpass("NTRIP 密码: ")
        config = Config(args.domain, args.ntrip_port, args.username, password, args.mountpoint)
    if not args.apply:
        print("dry-run：不会打开或写入串口；使用 --apply 才会实际配置。")
        try:
            configure(None, config, True, cfg_timeout=args.cfg_timeout)
        except ValueError as exc:
            print(f"配置参数无效: {exc}", file=sys.stderr)
            return 2
        return 0
    try:
        with open_serial(args.port_device, args.baud, prepare_4ga=args.prepare_4ga) as ser:
            configure(ser, config, False, cfg_timeout=args.cfg_timeout)
    except (SerialException, OSError, RuntimeError, ValueError) as exc:
        print(f"串口操作失败: {exc}", file=sys.stderr)
        return 2
    print("配置已保存。请检查 WTRTK 的 NTRIP 状态和 NETRXCNT。")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\n用户已取消配置。", file=sys.stderr)
        raise SystemExit(130)
