"""Read complete lines from the rotating motor log. Executed via ssh python3 -."""
import base64
import json
from pathlib import Path
import re
import sys
import time


NAME = re.compile(r"run(\d{8})(?:\.(\d+))?\.log")


def order(name):
    match = NAME.fullmatch(name)
    return match[1], int(match[2] or 0)


def follow(directory, cursor):
    name, offset = cursor
    initial = not name
    heartbeat = 0.0
    previous = None
    while True:
        files = sorted((p for p in directory.glob("run*.log") if NAME.fullmatch(p.name)),
                       key=lambda p: order(p.name))
        if initial and files:
            name = files[-1].name
            offset = files[-1].stat().st_size
        initial = False
        for path in files:
            if name and order(path.name) < order(name):
                continue
            if path.name != name or path.stat().st_size < offset:
                name, offset = path.name, 0
            with path.open("rb") as stream:
                stream.seek(offset)
                while True:
                    # 只交付完整日志行，避免向浏览器发送被轮转截断的记录。
                    line_start = stream.tell()
                    line = stream.readline()
                    if not line or not line.endswith(b"\n"):
                        stream.seek(line_start)
                        offset = line_start
                        break
                    offset += len(line)
                    yield [name, offset, base64.b64encode(line).decode("ascii")]
        if previous != (name, offset) or time.monotonic() >= heartbeat:
            yield [name, offset, ""]
            previous = name, offset
            heartbeat = time.monotonic() + 15
        # 日志低频写入，短轮询可避免把坐标送达时间再延后 1.5 秒。
        time.sleep(0.05)


if __name__ == "__main__":
    for frame in follow(Path("/home/forlinx/robot_cleaning/motor_start_log"),
                        (sys.argv[1], int(sys.argv[2]))):
        print(json.dumps(frame), flush=True)
