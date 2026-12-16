"""Read the active route and its fence from the device (executed over SSH)."""
import json
from pathlib import Path
import re
import sys

ROOT = Path("/home/forlinx/robot_cleaning")
ROUTES = ROOT / "src/rtk_nav/rtk_nav/cleaning_path"
ACTIVE = re.compile(r"成功加载路径文件:\s*\S*/([^/\s]+)\.txt|已发布当前路径ID:\s*([^\s,，]+)|\broute=([^:\s]+):")


def active_route():
    def order(path):
        parts = path.stem.split(".")
        return parts[0], int(parts[1]) if len(parts) > 1 else 0
    files = (p for p in (ROOT / "motor_start_log").glob("run*.log")
             if re.fullmatch(r"run\d{8}(?:\.\d+)?\.log", p.name))
    for path in sorted(files, key=order, reverse=True):
        with path.open(encoding="utf-8", errors="replace") as stream:
            route = None
            for line in stream:
                match = ACTIVE.search(line)
                if match:
                    route = next(value for value in match.groups() if value)
            if route:
                return route
    return ""


if __name__ == "__main__":
    route = sys.argv[1] if len(sys.argv) > 1 else active_route()
    if not re.fullmatch(r"[\w-]+", route):
        raise ValueError("No valid active route")
    text = (ROUTES / (route + ".txt")).read_text(encoding="utf-8")
    fence = ROUTES / (route + ".fence.json")
    print(json.dumps([route, text, json.loads(fence.read_text(encoding="utf-8")) if fence.exists() else None]))
