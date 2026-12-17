"""Local navigation preview with a resumable SSH event stream."""
import argparse
import base64
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import subprocess
from urllib.parse import parse_qs, urlsplit

from nav_log_follow import NAME
from nav_live_reference import ACTIVE
from plot_nav_log import FAULT_RE, OUTSIDE_RE, PAUSE_TRANSITION_RE, parse_route_text, project_fence
from plot_nav_log import (CHASSIS_HEARTBEAT_RE, EPOCH_RE, NAV_HEARTBEAT_RE,
                          SNAPSHOT_RE, Projector, _valid_lonlat)

TOOLS = Path(__file__).resolve().parent
BODY_HEADING_RE = re.compile(r"\b(?:yaw|imu)=([+-]?\d+(?:\.\d+)?)°?(?=\s|$)")


def coordinates(block, projector):
    points = []
    for line in block.decode("utf-8", "replace").splitlines():
        stamp = EPOCH_RE.search(line)
        if not stamp:
            continue
        route_match = ACTIVE.search(line)
        if route_match:
            route = next(value for value in route_match.groups() if value)
            points.append([float(stamp[1]), None, None, "route", route])
        match = SNAPSHOT_RE.search(line) or CHASSIS_HEARTBEAT_RE.search(line)
        kind, reason = "sample", ""
        if match:
            lon, lat = map(float, match.group(4, 5))
            if "PAUSE" in match.group(1, 2):
                kind, reason = "pause", match[3] or ""
        elif match := NAV_HEARTBEAT_RE.search(line):
            lon, lat = map(float, match.group(2, 3))
            if match[1] == "PAUSE":
                kind = "pause"
        elif match := OUTSIDE_RE.search(line):
            lon, lat = map(float, match.group(1, 2))
            kind = "outside"
        else:
            transition = PAUSE_TRANSITION_RE.search(line)
            if transition or FAULT_RE.search(line):
                points.append([float(stamp[1]), None, None,
                               "transition" if transition else "fault",
                               transition[2] if transition else "1024"])
            continue
        if _valid_lonlat(lon, lat):
            east, north = projector.lonlat_to_utm(lon, lat)
            point = [float(stamp[1]), east, north, kind, reason]
            if kind in ("sample", "pause"):
                # 车头朝向取底盘 yaw 或导航 imu，倒车时不能用 path_dir 代替。
                heading = BODY_HEADING_RE.search(line)
                point.append(float(heading[1]) if heading else None)
            points.append(point)
    return points


class Preview(SimpleHTTPRequestHandler):
    def do_GET(self):
        url = urlsplit(self.path)
        if url.path not in ("/tools/nav_preview/live", "/tools/nav_preview/reference"):
            return super().do_GET()
        if self.headers.get("Sec-Fetch-Site") == "cross-site":
            return self.send_error(403)
        if url.path.endswith("/reference"):
            route = parse_qs(url.query).get("route", [""])[0]
            if route and not re.fullmatch(r"[A-Za-z0-9_-]+", route):
                return self.send_error(400)
            cmd = ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=6",
                   "forlinxfrp", "python3", "-", *([route] if route else [])]
            try:
                raw = subprocess.check_output(cmd, input=(TOOLS / "nav_live_reference.py").read_bytes(), timeout=25)
                route, text, fence = json.loads(raw)
                projector = Projector(fence)
                points = []
                for index, lon, lat, heading in parse_route_text(text):
                    x, y = projector.lonlat_to_utm(lon, lat)
                    points.append(dict(idx=index, x=x, y=y, heading=heading))
                body = json.dumps(dict(id=route, color="#12752f", points=points,
                                       fence=project_fence(fence, projector))).encode()
            except (OSError, ValueError, subprocess.SubprocessError):
                return self.send_error(502, "Remote route unavailable")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
            return
        cursor = self.headers.get("Last-Event-ID") or parse_qs(url.query).get("cursor", [""])[0]
        name, _, offset = cursor.partition(":")
        if cursor and not (NAME.fullmatch(name) and re.fullmatch(r"[0-9]{1,18}", offset)):
            return self.send_error(400)
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        command = ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=6",
                   "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=2",
                   "forlinxfrp", "python3", "-u", "-", name or "''", offset or "0"]
        projector = Projector(None)
        with (TOOLS / "nav_log_follow.py").open("rb") as script:
            with subprocess.Popen(command, stdin=script, stdout=subprocess.PIPE) as proc:
                try:
                    for line in proc.stdout:
                        name, offset, encoded = json.loads(line)
                        points = coordinates(base64.b64decode(encoded), projector)
                        event_id = f"id: {name}:{offset}\n" if name else ""
                        self.wfile.write(f"{event_id}data: {json.dumps(points)}\n\n".encode())
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                    pass
                finally:
                    proc.kill()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8767)
    parser.add_argument("--bind", default="127.0.0.1")
    args = parser.parse_args()
    handler = partial(Preview, directory=str(TOOLS.parent))
    ThreadingHTTPServer((args.bind, args.port), handler).serve_forever()
