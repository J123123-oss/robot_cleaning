@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"

rem ===== 监听配置 =====
rem BIND=0.0.0.0 -> 局域网 / Tailscale 上的其他设备也能访问
rem 只想本机看，改成 127.0.0.1
set "PORT=8767"
set "BIND=0.0.0.0"
set "PAGE=tools/nav_preview/nav_track.html"
set "OUTPUT=tools\nav_preview\nav_track.html"
set "WINTITLE=运行日志预览服务 - %PORT%"

where python >nul 2>&1
if errorlevel 1 (
    echo [错误] 未找到 Python，请先安装 Python 并加入 PATH。
    pause
    exit /b 1
)

rem ===== 1. 生成预览页面 =====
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

rem ===== 2. 端口处理 =====
rem 退出码: 0=已在 0.0.0.0 上运行  1=端口空闲  2=已停掉仅本机可见的旧服务  3=被其他程序占用
powershell -NoProfile -ExecutionPolicy Bypass -Command "$c=Get-NetTCPConnection -State Listen -LocalPort %PORT% -ErrorAction SilentlyContinue; if(-not $c){exit 1}; $a=$c.LocalAddress|Sort-Object -Unique; if(($a -contains '0.0.0.0') -or ($a -contains '::')){exit 0}; $procId=($c|Select-Object -First 1).OwningProcess; $p=Get-CimInstance Win32_Process -Filter ('ProcessId='+$procId) -ErrorAction SilentlyContinue; if($p -and ($p.CommandLine -match 'http\.server')){Stop-Process -Id $procId -Force; Start-Sleep -Milliseconds 900; exit 2}; exit 3"
if errorlevel 3 (
    echo [错误] 端口 %PORT% 已被其他程序占用，请关闭该程序，或修改脚本顶部的 PORT 变量。
    pause
    exit /b 1
)
if errorlevel 2 echo 已停止仅本机可见的旧预览服务，改为局域网模式重启。
if errorlevel 1 (
    start "%WINTITLE%" cmd /k python -m http.server %PORT% --bind %BIND%
    ping -n 3 127.0.0.1 >nul
)

rem ===== 3. 打印可访问地址 =====
echo.
echo ============================================================
echo   日志预览服务  监听 %BIND%:%PORT%
echo ------------------------------------------------------------
powershell -NoProfile -ExecutionPolicy Bypass -Command "$gw=(Get-NetRoute -DestinationPrefix '0.0.0.0/0' -ErrorAction SilentlyContinue|Sort-Object RouteMetric|Select-Object -First 1).InterfaceIndex; $lan=$null; if($gw){$lan=(Get-NetIPAddress -AddressFamily IPv4 -InterfaceIndex $gw -ErrorAction SilentlyContinue|Where-Object{$_.IPAddress -notlike '169.254.*'}|Select-Object -First 1).IPAddress}; $ts=(Get-NetIPAddress -AddressFamily IPv4 -ErrorAction SilentlyContinue|Where-Object{$_.InterfaceAlias -eq 'Tailscale'}|Select-Object -First 1).IPAddress; $pg='%PAGE%'; Write-Host ('   本机       http://localhost:%PORT%/'+$pg); if($lan){Write-Host ('   同一WiFi   http://'+$lan+':%PORT%/'+$pg)}else{Write-Host '   同一WiFi   (未检测到局域网地址)'}; if($ts){Write-Host ('   Tailscale  http://'+$ts+':%PORT%/'+$pg)}else{Write-Host '   Tailscale  (未检测到，手机需安装并登录同一账号)'}"
powershell -NoProfile -ExecutionPolicy Bypass -Command "$port='%PORT%'; $ok=$false; foreach($r in Get-NetFirewallRule -Direction Inbound -Action Allow -Enabled True -ErrorAction SilentlyContinue){ $pf=$r|Get-NetFirewallPortFilter -ErrorAction SilentlyContinue; if($pf -and $pf.Protocol -eq 'TCP'){ $lp=@($pf.LocalPort); if($lp -contains $port -or $lp -contains 'Any'){ if($r.Profile -match 'Any|Private'){$ok=$true;break} } } }; if($ok){Write-Host '   防火墙    已放行'}else{Write-Host '   防火墙    未找到放行规则；若其他设备打不开，请用【管理员 PowerShell】执行：'; Write-Host ('             New-NetFirewallRule -DisplayName NavPreview'+$port+' -Direction Inbound -Protocol TCP -LocalPort '+$port+' -Action Allow -Profile Any')}"
echo ============================================================
echo   停止服务：关闭标题为“%WINTITLE%”的窗口即可。
echo.

if not defined NAV_PREVIEW_NO_BROWSER start "" "http://localhost:%PORT%/%PAGE%"
if not defined NAV_PREVIEW_NO_PAUSE (
    echo 按任意键关闭本窗口（预览服务继续在另一个窗口运行）。
    pause >nul
)
