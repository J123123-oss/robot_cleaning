@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"

set "PORT=8767"
set "PAGE=tools/nav_preview/nav_track.html"
set "OUTPUT=tools\nav_preview\nav_track.html"

where python >nul 2>&1
if errorlevel 1 (
    echo [错误] 未找到 Python，请先安装 Python 并加入 PATH。
    pause
    exit /b 1
)

if "%~1"=="" (
    echo 未指定日志，默认读取 rtklog 下最近 7 天的 run*.log。
    python tools/plot_nav_log.py --output "%OUTPUT%"
) else (
    echo 使用日志: %*
    python tools/plot_nav_log.py --log %* --output "%OUTPUT%"
)
if errorlevel 1 (
    echo [错误] 日志预览生成失败，请检查日志文件路径和内容。
    pause
    exit /b 1
)

if not exist "%PAGE%" (
    echo [错误] 找不到页面文件：%PAGE%
    pause
    exit /b 1
)

python -c "import socket,sys; s=socket.socket(); s.settimeout(0.5); sys.exit(0 if s.connect_ex(('127.0.0.1',%PORT%))==0 else 1)"
if errorlevel 1 (
    start "运行日志预览服务 - 8767" cmd /k python -m http.server %PORT% --bind 127.0.0.1
    ping -n 2 127.0.0.1 >nul
)
start "" "http://localhost:%PORT%/%PAGE%"

echo 已打开 http://localhost:%PORT%/%PAGE%
echo 页面不需要 SVG 底图或标定；关闭“运行日志预览服务 - 8767”窗口即可停止服务。
ping -n 3 127.0.0.1 >nul
