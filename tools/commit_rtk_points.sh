#!/usr/bin/env bash
set -euo pipefail

# systemd/SSH 环境可能没有继承终端 locale；统一使用 UTF-8，避免中文日志和
# 点位文件在自动提交时被错误解释。文件内容本身仍由 Python 以 UTF-8 写入。
export LANG="${LANG:-C.UTF-8}"
export LC_ALL="${LC_ALL:-C.UTF-8}"

cd "$(dirname "$0")/.."
POINTS_FILE="src/rtk_nav/rtk_nav/config/rtk_points.md"
BRANCH="$(git rev-parse --abbrev-ref HEAD)"
if [ "$BRANCH" = "HEAD" ]; then
    echo "当前处于 detached HEAD，拒绝推送 RTK 点位" >&2
    exit 1
fi

python3 - "$POINTS_FILE" <<'PY'
from pathlib import Path
import sys

path = Path(sys.argv[1])
if not path.exists():
    raise SystemExit(f"missing {path}")
data = path.read_bytes()
if b"\x00" in data:
    cleaned = data.replace(b"\x00", b"")
    path.write_bytes(cleaned)
    print(f"removed {len(data) - len(cleaned)} NUL bytes from {path}")
    data = cleaned
data.decode("utf-8")
PY

git add "$POINTS_FILE"
if git diff --cached --quiet; then
    echo "rtk_points.md 无变化，直接推送当前分支"
else
    git -c i18n.commitEncoding=UTF-8 \
        -c i18n.logOutputEncoding=UTF-8 \
        commit -m "data: update RTK points"
fi
git push origin "$BRANCH"
