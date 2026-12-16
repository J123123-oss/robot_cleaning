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
from plot_nav_log import (CHASSIS_HEARTBEAT_RE, EPOCH_RE, NAV_HEARTBEAT_RE,
                          SNAPSHOT_RE, Projector, _valid_lonlat)

TOOLS = Path(__file__).resolve().parent


def coordinates(block, projector):
    points = []
    for line in block.decode("utf-8", "replace").splitlines():
        stamp = EPOCH_RE.search(line)
        if not stamp:
            continue
        match = SNAPSHOT_RE.search(line) or CHASSIS_HEARTBEAT_RE.search(line)
        if match:
            lon, lat = map(float, match.group(4, 5))
        else:
            match = NAV_HEARTBEAT_RE.search(line)
            if not match:
                continue
            lon, lat = map(float, match.group(2, 3))
        if _valid_lonlat(lon, lat):
            east, north = projector.lonlat_to_utm(lon, lat)
            points.append([float(stamp[1]), east, north])
    return points


class Preview(SimpleHTTPRequestHandler):
    def do_GET(self):
        url = urlsplit(self.path)
        if url.path != "/tools/nav_preview/live":
            return super().do_GET()
        if self.headers.get("Sec-Fetch-Site") == "cross-site":
            return self.send_error(403)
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
    args = parser.parse_args()
    handler = partial(Preview, directory=str(TOOLS.parent))
    ThreadingHTTPServer(("127.0.0.1", args.port), handler).serve_forever()
