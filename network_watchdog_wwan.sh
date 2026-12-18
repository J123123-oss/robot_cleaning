#!/bin/bash
set -u
set -o pipefail
export LC_ALL=C

PROFILE="${WWAN_PROFILE:-4G-CMNET}"
MODEM_DEVICE="${WWAN_MODEM_DEVICE:-cdc-wdm0}"
TARGET_IP="${WWAN_TARGET_IP:-121.40.57.48}"
TARGET_PORT="${WWAN_TARGET_PORT:-7000}"
CHECK_INTERVAL="${WWAN_CHECK_INTERVAL:-15}"
MAX_FAIL="${WWAN_MAX_FAIL:-5}"
ROUTE_FAIL_MAX="${WWAN_ROUTE_FAIL_MAX:-$MAX_FAIL}"
GRACE="${WWAN_START_GRACE:-120}"
REGISTER_WAIT="${WWAN_REGISTER_WAIT:-180}"
ACTIVATE_TIMEOUT="${WWAN_ACTIVATE_TIMEOUT:-120}"
COOLDOWN="${WWAN_COOLDOWN:-900}"
STABLE="${WWAN_STABLE_COUNT:-3}"
PUBLIC_TARGETS="${WWAN_PUBLIC_TARGETS:-223.5.5.5 119.29.29.29}"
ROUTE_METRIC="${WWAN_TARGET_ROUTE_METRIC:-50}"
FRPC_SERVICE="${WWAN_FRPC_SERVICE:-frpc.service}"
FRPC_RESTART_COOLDOWN="${WWAN_FRPC_RESTART_COOLDOWN:-300}"
log() {
    echo "[$(date '+%Y-%m-%d %H:%M:%S')] $1"
}


bounded() { timeout -k 3 "$@"; }
nmcli() { bounded 8 nmcli "$@"; }
ip() { bounded 5 ip "$@"; }
systemctl() { bounded 25 systemctl "$@"; }

get_ip() {
    local rows
    rows=$(ip -4 -o addr show dev "$1") || return 1
    awk 'NR==1 {split($4,a,"/"); print a[1]}' <<< "$rows"
}

# 0 已连接，1 确认无连接，2 查询失败。无论哪条出口，只要已有会话就保护。
session_status() {
    local sockets
    sockets=$(bounded 5 ss -Hnt state established dst "$TARGET_IP:$TARGET_PORT") || return 2
    [[ -n $sockets ]]
}

safe_to_change() {
    local rc=0
    session_status || rc=$?
    (( rc == 1 ))
}

# 只管理本脚本指定 metric 的路由。路由变化本身不触发 FRP 重启。
route_update() {
    local routes current defaults gateway other source
    routes=$(ip -4 route show "$TARGET_IP/32") || return
    current=$(awk -v m="$ROUTE_METRIC" '{for(i=1;i<NF;i++) if($i=="metric" && $(i+1)==m) print}' <<< "$routes")
    if [[ $1 == primary ]]; then
        defaults=$(ip -4 route show default dev "$iface") || return
        gateway=$(awk 'NR==1 && $2=="via" {print $3}' <<< "$defaults")
        [[ -n $gateway ]] || gateway=$(nmcli -g IP4.GATEWAY device show "$MODEM_DEVICE") || return
        [[ $gateway =~ ^[0-9.]+$ ]] || return
        [[ " $current " == *" via $gateway dev $iface "* && " $current " == *" src $address "* ]] && return
        safe_to_change || return
        ip route replace "$TARGET_IP/32" via "$gateway" dev "$iface" src "$address" metric "$ROUTE_METRIC"
    else
        [[ -n $last_iface && " $current " == *" dev $last_iface "* ]] || return
        defaults=$(ip -4 route show default) || return
        other=$(awk 'NR==1 {for(i=1;i<NF;i++) if($i=="dev") print $(i+1)}' <<< "$defaults")
        [[ -n $other && $other != "$last_iface" ]] || return
        source=$(get_ip "$other") && [[ -n $source ]] || return
        tcp "$other" "$source" "$TARGET_IP" "$TARGET_PORT" || return
        safe_to_change || return
        ip route del "$TARGET_IP/32" dev "$last_iface" metric "$ROUTE_METRIC"
    fi
}

# 仅连接阶段的网络错误算失败。工具缺失、绑定失败等返回未知。
tcp() {
    bounded 7 python3 -c 'import socket, sys
iface, source, host, port = sys.argv[1:]
try:
    with socket.socket() as s:
        s.settimeout(4)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, iface.encode()+b"\0")
        s.bind((source,0))
        try:
            s.connect((host,int(port)))
        except OSError:
            sys.exit(1)
except Exception:
    sys.exit(2)' "$@"
}

ping_ok() {
    local result rc=0
    result=$(bounded 8 ping -n -c 3 -W 2 -I "$iface" "$1") || rc=$?
    (( rc <= 1 )) && [[ $result == *"packets transmitted"* ]] || return 2
    awk '/packets transmitted/ && $4 >= 2 {ok=1} END {exit !ok}' <<< "$result"
}

probe() {
    local host attempt uncertain=0
    link=unknown iface="" address=""
    nm_state=$(nmcli -g GENERAL.STATE device show "$MODEM_DEVICE") || return
    nm_state=${nm_state%% *}
    [[ $nm_state =~ ^[0-9]+$ ]] || return
    iface=$(nmcli -g GENERAL.IP-IFACE device show "$MODEM_DEVICE") || return
    # 未激活时 NM 可能只返回控制口，它没有可供 ip addr 查询的数据接口。
    if [[ -z $iface || $iface == -- || $iface == "$MODEM_DEVICE" ]]; then
        [[ $nm_state != 100 ]] && link=offline
        return
    fi
    address=$(get_ip "$iface") || return
    if [[ -z $address ]]; then
        link=offline
        return
    fi
    last_iface=$iface
    for attempt in 1 2; do
        if tcp "$iface" "$address" "$TARGET_IP" "$TARGET_PORT"; then
            link=online
            return
        elif (( $? != 1 )); then uncertain=1; fi
    done
    for host in $PUBLIC_TARGETS; do
        if tcp "$iface" "$address" "$host" 53; then link=public; return
        elif (( $? != 1 )); then uncertain=1; fi
        if ping_ok "$host"; then
            link=public
            return
        elif (( $? != 1 )); then uncertain=1; fi
    done
    if ping_ok "$TARGET_IP"; then link=public
    elif (( $? == 1 && !uncertain )); then link=offline
    fi
}

read_modem() {
    local path info
    modem="" state=""
    path=$(nmcli -g GENERAL.UDI device show "$MODEM_DEVICE") || return 1
    modem=${path##*/}
    [[ $modem =~ ^[0-9]+$ ]] || return 1
    info=$(bounded 8 mmcli -m "$modem" -K) || return 1
    state=$(awk '$1=="modem.generic.state" {print $NF}' <<< "$info")
    [[ -n $state && $state != unknown ]]
}

action() {
    local result rc
    result=$(bounded "$@" 2>&1)
    rc=$?
    log "L$level $* rc=$rc ${result:0:240}"
    return "$rc"
}


# 只有新提交的激活才获得一次新等待期。补拨不得缩短原阶段。
dial() {
    if action 12 nmcli --wait 0 connection up id "$PROFILE"; then
        dial_until=$((SECONDS + ACTIVATE_TIMEOUT))
    else
        log "激活请求失败，下一轮重新检查"
    fi
}

recover() {
    local after
    pending_up=0
    if (( level == 4 )); then
        log "本轮恢复耗尽，冷却 ${COOLDOWN}s"
        cooldown_until=$((SECONDS + COOLDOWN))
        level=0
        return
    fi
    safe_to_change || return
    level=$((level + 1))
    log "进入 L$level 离线=$((SECONDS-offline_since))s NM=$nm_state modem=$modem/$state"
    case $level in
        1)
            if (( nm_state >= 40 && nm_state <= 100 )); then
                action 18 nmcli --wait 15 connection down id "$PROFILE"
                after=$(nmcli -g GENERAL.STATE device show "$MODEM_DEVICE") || after=""
                if [[ ${after%% *} != 30 ]]; then
                    log "旧激活尚未确认退出，停止本轮重拨"
                    return
                fi
            fi
            dial ;;
        2)
            action 30 mmcli -m "$modem" --disable || log "停用失败，仍尝试确保模块使能"
            if ! action 30 mmcli -m "$modem" --enable; then
                enable_retry=1
                return
            fi
            dial ;;
        3)
            if action 40 systemctl restart ModemManager.service; then
                pending_up=1
                stage_until=$((SECONDS + ACTIVATE_TIMEOUT))
            fi ;;
        4)
            if action 35 mmcli -m "$modem" --reset; then
                reset_id=$modem
                pending_up=1
                stage_until=$((SECONDS + REGISTER_WAIT))
            fi ;;
    esac
}

init_monitor() {
    level=0 fail_count=0 good=0 offline_since=-1 pending_up=0 enable_retry=0
    reset_id="" last_iface="" previous=unknown
    startup_until=$((SECONDS + GRACE))
    stage_until=0 dial_until=0 cooldown_until=0 registration_until=0
    tcp_good=0 absent=0 frp_fail=0 frp_retry=0
}

monitor_frp() {
    local status=0
    session_status || status=$?
    if (( status != 1 )); then
        absent=0
        (( status == 0 )) && frp_fail=0
        return
    fi
    frp_fail=$((frp_fail+1))
    if [[ $link != online ]]; then
        absent=0
        (( frp_fail % MAX_FAIL == 0 )) && log "公网可达，FRP 不通，保留连接"
        return
    fi
    absent=$((absent+1))
    (( SECONDS >= startup_until && tcp_good >= STABLE )) || return
    route_update primary
    (( absent >= MAX_FAIL && SECONDS >= frp_retry )) || return
    safe_to_change || return
    action 12 systemctl --no-block restart "$FRPC_SERVICE"
    frp_retry=$((SECONDS + FRPC_RESTART_COOLDOWN))
    absent=0
}

tick() {
    probe
    if [[ $link != "$previous" ]]; then
        log "链路 $previous -> $link NM=$nm_state iface=$iface ip=$address L$level"
        previous=$link
    fi
    if [[ $link == online || $link == public ]]; then
        fail_count=0
        good=$((good+1))
        if [[ $link == online ]]; then tcp_good=$((tcp_good+1)); else tcp_good=0; fi
        monitor_frp
        if (( good == STABLE )); then
            log "4G 数据稳定，FRP 端口状态=$link，结束 L$level"
            level=0 offline_since=-1 registration_until=0 reset_id=""
            pending_up=0 enable_retry=0 stage_until=0 dial_until=0 cooldown_until=0
        fi
        return
    fi
    good=0 tcp_good=0 absent=0
    if [[ $link == unknown ]]; then
        fail_count=0
        return
    fi
    (( offline_since >= 0 )) || offline_since=$SECONDS
    fail_count=$((fail_count+1))
    (( SECONDS >= startup_until && SECONDS >= cooldown_until )) || return
    safe_to_change || return
    if ! read_modem; then
        log "模块状态未知，暂停破坏性恢复"
        return
    fi
    if [[ -n $reset_id && $reset_id != "$modem" ]]; then
        log "ModemManager 对象变化 $reset_id -> $modem，USB 枚举未确认"
        reset_id=""
    fi
    if (( enable_retry )); then
        enable_retry=0
        if action 30 mmcli -m "$modem" --enable; then dial; fi
        return
    fi
    if (( pending_up )) && [[ $state == registered && $nm_state == 30 ]]; then
        pending_up=0
        dial
        return
    fi
    if (( fail_count >= ROUTE_FAIL_MAX )); then route_update backup; fi
    (( fail_count >= MAX_FAIL )) || return
    if (( cooldown_until > 0 )); then cooldown_until=0 registration_until=0; fi
    if (( level == 0 && registration_until == 0 )) &&
        [[ $state == searching || $state == connecting || $nm_state =~ ^[4-9][0-9]$ ]]; then
        registration_until=$((SECONDS + REGISTER_WAIT))
        log "等待已有注册完成，最多 ${REGISTER_WAIT}s"
    fi
    (( SECONDS >= registration_until && SECONDS >= stage_until && SECONDS >= dial_until )) || return
    if (( level == 4 )) && [[ -n $reset_id ]]; then
        log "复位后未确认模块对象变化，数据仍不通"
        reset_id=""
    fi
    recover
}

if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
    init_monitor
    log "WWAN 看门狗启动: profile=$PROFILE grace=$GRACE interval=$CHECK_INTERVAL"
    while true; do
        tick
        if [[ -n ${WATCHDOG_USEC:-} ]]; then
            bounded 5 systemd-notify WATCHDOG=1 || log "心跳通知失败"
        fi
        sleep "$CHECK_INTERVAL"
    done
fi
