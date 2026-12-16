#!/usr/bin/env bash
# 在 Linux / GitHub Codespaces 里生成并托管导航日志预览页面。
# 用法:
#   bash tools/serve_nav_preview.sh                 # 用 rtklog 下最近 7 天的 run*.log
#   bash tools/serve_nav_preview.sh rtklog/run20261207.log   # 指定日志
#   PORT=9000 bash tools/serve_nav_preview.sh       # 换端口
set -euo pipefail

cd "$(dirname "$0")/.."
REPO_ROOT="$(pwd)"
PORT="${PORT:-8767}"
PAGE="tools/nav_preview/nav_track.html"
OUTPUT="tools/nav_preview/nav_track.html"

if ! command -v python3 >/dev/null 2>&1; then
    echo "[错误] 未找到 python3" >&2
    exit 1
fi

echo "== 生成预览页面 =="
if [ "$#" -eq 0 ]; then
    echo "未指定日志，读取 rtklog 下最近 7 天的 run*.log"
    python3 tools/plot_nav_log.py --output "$OUTPUT"
else
    echo "使用日志: $*"
    python3 tools/plot_nav_log.py --log "$@" --output "$OUTPUT"
fi

if [ ! -f "$PAGE" ]; then
    echo "[错误] 找不到页面文件: $PAGE" >&2
    exit 1
fi

echo
echo "============================================================"
echo "  本地实时预览 http://localhost:$PORT/$PAGE"
exec python3 tools/serve_nav_preview.py --port "$PORT"
