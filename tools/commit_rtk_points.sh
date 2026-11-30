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

# 设备 origin 是 GitHub 的 Gitea 镜像，只读不能推送。
# 推送时临时切换 origin 到 GitHub 上游，结束后无论成功失败都恢复原地址。
if git remote get-url github > /dev/null 2>&1; then
    GITHUB_URL="$(git remote get-url github)"
else
    GITHUB_URL="${RTK_POINTS_GITHUB_URL:-git@github.com:J123123-oss/robot_cleaning.git}"
fi
ORIGIN_URL="$(git remote get-url origin)"
restore_origin() {
    git remote set-url origin "$ORIGIN_URL"
}
trap restore_origin EXIT

if [ "$ORIGIN_URL" != "$GITHUB_URL" ]; then
    echo "临时将 origin 切换为 GitHub 上游: $GITHUB_URL"
    git remote set-url origin "$GITHUB_URL"
fi
git push origin "$BRANCH"

restore_origin
trap - EXIT
echo "已恢复 origin: $ORIGIN_URL"
