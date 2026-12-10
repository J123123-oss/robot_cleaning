#!/bin/bash
set -u

PROFILE="${WWAN_PROFILE:-4G-CMNET}"
MODEM_DEVICE="${WWAN_MODEM_DEVICE:-cdc-wdm0}"
TARGET_IP="${WWAN_TARGET_IP:-121.40.57.48}"
TARGET_PORT="${WWAN_TARGET_PORT:-7000}"
CHECK_INTERVAL="${WWAN_CHECK_INTERVAL:-15}"
MAX_FAIL="${WWAN_MAX_FAIL:-5}"
PING_COUNT="${WWAN_PROBE_PING_COUNT:-3}"
PING_MIN_OK="${WWAN_PROBE_PING_MIN_OK:-2}"
TCP_TRIES="${WWAN_PROBE_TCP_TRIES:-2}"
RECOVERY_WAIT="${WWAN_RECOVERY_WAIT:-90}"
ACTIVATE_TIMEOUT="${WWAN_ACTIVATE_TIMEOUT:-90}"
GRACE_AFTER_RECOVERY="${WWAN_POST_RECOVERY_GRACE:-120}"
BACKOFF_SEQ="${WWAN_BACKOFF_SEQ:-60 120 300}"
ROUTE_METRIC="${WWAN_TARGET_ROUTE_METRIC:-50}"
FRPC_SERVICE="${WWAN_FRPC_SERVICE:-frpc.service}"
FRPC_RESTART_COOLDOWN="${WWAN_FRPC_RESTART_COOLDOWN:-10}"

log() {
    echo "[$(date '+%Y-%m-%d %H:%M:%S')] $1"
}

get_data_interface() {
    local iface
    iface=$(nmcli -g GENERAL.IP-IFACE device show "$MODEM_DEVICE" 2>/dev/null | tail -n 1)
    if [ -n "$iface" ] && [ "$iface" != "--" ]; then
        printf '%s\n' "$iface"
        return 0
    fi

    iface=$(nmcli -t -f DEVICE,TYPE device status 2>/dev/null | awk -F: '$2 == "gsm" {print $1; exit}')
    if [ -n "$iface" ] && [ "$iface" != "--" ]; then
        printf '%s\n' "$iface"
        return 0
    fi

    return 1
}

get_ip() {
    local iface="$1"
    ip -4 -o addr show dev "$iface" 2>/dev/null | awk '{split($4, parts, "/"); print parts[1]; exit}'
}

get_gateway() {
    local iface="$1" gateway
    gateway=$(ip route show default dev "$iface" 2>/dev/null | awk 'NR == 1 {for (i = 1; i <= NF; i++) if ($i == "via") {print $(i + 1); exit}}')
    if [ -z "$gateway" ]; then
        gateway=$(nmcli -g IP4.GATEWAY device show "$MODEM_DEVICE" 2>/dev/null | tail -n 1)
    fi
    [ -n "$gateway" ] && [ "$gateway" != "--" ] || return 1
    printf '%s\n' "$gateway"
}

get_target_route() {
    ip -4 route show "$TARGET_IP/32" 2>/dev/null | head -n 1
}

ensure_target_route() {
    local iface="$1" ip gateway
    ip=$(get_ip "$iface")
    [ -n "$ip" ] || return 1
    gateway=$(get_gateway "$iface") || return 1
    ip route replace "$TARGET_IP/32" via "$gateway" dev "$iface" src "$ip" metric "$ROUTE_METRIC"
}

remove_target_route() {
    ip route del "$TARGET_IP/32" 2>/dev/null || true
}

last_frpc_restart=0
boot_epoch=$(date +%s)
FRPC_BOOT_GRACE="${WWAN_FRPC_BOOT_GRACE:-120}"

route_dev() {
    printf '%s\n' "$1" | awk '{for (i = 1; i <= NF; i++) if ($i == "dev") {print $(i + 1); exit}}'
}

restart_frpc() {
    local reason="$1" now
    now=$(date +%s)

    if ! systemctl is-active --quiet "$FRPC_SERVICE"; then
        return 0
    fi

    if [ $((now - boot_epoch)) -lt "$FRPC_BOOT_GRACE" ]; then
        log "启动静默期内(${FRPC_BOOT_GRACE}s)，跳过 FRP 重启: reason=$reason"
        return 0
    fi

    if [ "$last_frpc_restart" -ne 0 ] && [ $((now - last_frpc_restart)) -lt "$FRPC_RESTART_COOLDOWN" ]; then
        log "跳过 FRP 重启，仍在冷却时间内: reason=$reason"
        return 0
    fi

    log "FRP 路径发生变化，重建 $FRPC_SERVICE: reason=$reason"
    if systemctl restart "$FRPC_SERVICE"; then
        last_frpc_restart="$now"
    else
        log "重建 $FRPC_SERVICE 失败"
    fi
}

install_target_route() {
    local iface="$1" before after before_dev
    [ -n "$iface" ] || return 1
    before=$(get_target_route)
    if ! ensure_target_route "$iface"; then
        return 1
    fi

    after=$(get_target_route)
    [ "$before" = "$after" ] && return 0

    # 出口网卡没变时只更新路由（地址/metric 变化），不重建 frp，避免自断隧道
    before_dev=$(route_dev "$before")
    if [ -n "$before_dev" ] && [ "$before_dev" = "$iface" ]; then
        return 0
    fi

    restart_frpc "4G 路由更新"
}

remove_target_route_for_failover() {
    local before after alt_default
    before=$(get_target_route)
    remove_target_route
    after=$(get_target_route)
    [ "$before" = "$after" ] && return 0

    # 没有备用出口（无 WiFi 等）时不重建 frp：重建也只剩 4G，白白断隧道
    alt_default=$(ip route show default 2>/dev/null | grep -v "dev wwan0" | head -n 1)
    if [ -z "$alt_default" ]; then
        log "4G 不可用且无备用默认路由，保留现有 FRP 连接，不做重建"
        return 0
    fi

    restart_frpc "4G 不可用，回退系统默认路由"
}

probe_tcp_on_interface() {
    local iface="$1" ip="$2"
    python3 -c 'import socket, sys
iface, source, target, port = sys.argv[1:]
sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
sock.settimeout(4)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, iface.encode() + b"\0")
sock.bind((source, 0))
sock.connect((target, int(port)))
sock.close()' "$iface" "$ip" "$TARGET_IP" "$TARGET_PORT" >/dev/null 2>&1
}

# 抗抖动探测：ping 取多数通过，TCP 允许多次尝试
# 结果写入 PROBE_DETAIL，供日志输出
PROBE_DETAIL="未探测"
probe() {
    local iface ip ok i
    PROBE_DETAIL="无数据接口"
    iface=$(get_data_interface) || return 1
    ip=$(get_ip "$iface")
    if [ -z "$ip" ]; then
        PROBE_DETAIL="iface=$iface 无IPv4"
        return 1
    fi

    ok=0
    for i in $(seq 1 "$PING_COUNT"); do
        ping -c 1 -W 3 -I "$iface" "$TARGET_IP" >/dev/null 2>&1 && ok=$((ok + 1))
        [ "$ok" -ge "$PING_MIN_OK" ] && break
    done
    if [ "$ok" -lt "$PING_MIN_OK" ]; then
        PROBE_DETAIL="iface=$iface ping=$ok/$PING_COUNT"
        return 1
    fi

    for i in $(seq 1 "$TCP_TRIES"); do
        if probe_tcp_on_interface "$iface" "$ip"; then
            PROBE_DETAIL="iface=$iface ping=$ok/$PING_COUNT tcp=ok"
            return 0
        fi
        [ "$i" -lt "$TCP_TRIES" ] && sleep 2
    done

    PROBE_DETAIL="iface=$iface ping=$ok/$PING_COUNT tcp=fail"
    return 1
}

modem_state() {
    nmcli -g GENERAL.STATE device show "$MODEM_DEVICE" 2>/dev/null | tail -n 1
}

wait_for_ready() {
    local started now iface ip state
    started=$(date +%s)
    while :; do
        if probe; then
            iface=$(get_data_interface 2>/dev/null || true)
            if [ -n "$iface" ]; then
                install_target_route "$iface" || log "4G 已恢复，但无法安装 FRP 目标动态路由"
            fi
            ip=$(get_ip "$iface" 2>/dev/null || true)
            now=$(date +%s)
            log "4G 恢复成功: profile=$PROFILE, iface=${iface:-无}, ip=${ip:-无}, target=$TARGET_IP:$TARGET_PORT, 用时 $((now - started))s"
            return 0
        fi

        state=$(modem_state)
        case "$state" in
            *failed*|*unmanaged*|*unavailable*)
                log "调制解调器状态异常 (state=${state:-未知})，提前结束本轮等待: $PROBE_DETAIL"
                return 1
                ;;
        esac

        now=$(date +%s)
        [ $((now - started)) -ge "$RECOVERY_WAIT" ] && break
        sleep 5
    done

    log "等待 ${RECOVERY_WAIT}s 仍未就绪: $PROBE_DETAIL"
    return 1
}

activate_profile() {
    local state state_id
    state=$(modem_state)
    state_id="${state%% *}"

    if [[ "$state_id" =~ ^[0-9]+$ ]] && [ "$state_id" -ge 40 ] && [ "$state_id" -lt 100 ]; then
        log "NetworkManager 正在拨号 (state=$state)，不重复触发激活"
        return 0
    fi

    timeout --signal=TERM --kill-after=5 "$ACTIVATE_TIMEOUT" nmcli connection up id "$PROFILE" >/dev/null 2>&1
    local result=$?
    if [ "$result" -eq 0 ]; then
        return 0
    fi

    if [ "$result" -eq 124 ] || [ "$result" -eq 137 ]; then
        log "拨号命令超过 ${ACTIVATE_TIMEOUT}s，取消当前 NetworkManager 激活"
        timeout 10 nmcli connection down id "$PROFILE" >/dev/null 2>&1 || true
    fi
    return "$result"
}

reset_modem() {
    local udi modem_id
    udi=$(nmcli -g GENERAL.UDI device show "$MODEM_DEVICE" 2>/dev/null | tail -n 1)
    modem_id="${udi##*/}"
    if [ -z "$modem_id" ] || [ "$modem_id" = "--" ] || [ "$modem_id" = "$udi" ]; then
        log "无法确定 ModemManager 模块编号，跳过模块复位"
        return 1
    fi

    log "复位 ModemManager 模块: $modem_id"
    mmcli -m "$modem_id" --reset >/dev/null 2>&1
}

# 分级恢复：1 重新激活 → 2 断开重激活 → 3 复位 Modem 模块
recover_once() {
    case "$recovery_stage" in
        1)
            log "恢复第 1 级: 重新激活 $PROFILE"
            activate_profile || true
            ;;
        2)
            log "恢复第 2 级: 断开并重新激活 $PROFILE"
            timeout 20 nmcli connection down id "$PROFILE" >/dev/null 2>&1 || true
            sleep 3
            activate_profile || true
            ;;
        *)
            log "恢复第 3 级: 复位 Modem 模块"
            reset_modem || return 1
            sleep 15
            ;;
    esac

    wait_for_ready
}

backoff_seconds() {
    local idx="$1" i value last
    last=0
    i=0
    for value in $BACKOFF_SEQ; do
        last="$value"
        [ "$i" -eq "$idx" ] && { printf '%s\n' "$value"; return 0; }
        i=$((i + 1))
    done
    printf '%s\n' "$last"
}

log "WWAN 看门狗启动: profile=$PROFILE, modem=$MODEM_DEVICE, target=$TARGET_IP:$TARGET_PORT, interval=${CHECK_INTERVAL}s, max_fail=$MAX_FAIL, ping=${PING_MIN_OK}/${PING_COUNT}, tcp_tries=$TCP_TRIES, grace=${GRACE_AFTER_RECOVERY}s"

fail_count=0
recovery_stage=1
backoff_index=0
next_recovery_at=0
grace_until=0
last_state="unknown"

while true; do
    now=$(date +%s)
    if probe; then
        iface=$(get_data_interface 2>/dev/null || true)
        if [ -n "$iface" ] && ! install_target_route "$iface"; then
            log "4G 探测成功，但无法安装 FRP 目标动态路由"
        fi
        if [ "$last_state" != "healthy" ]; then
            ip=$(get_ip "$iface" 2>/dev/null || true)
            log "4G 网络正常，FRP 目标路由走当前 4G: profile=$PROFILE, iface=${iface:-无}, ip=${ip:-无}, target=$TARGET_IP:$TARGET_PORT"
            last_state="healthy"
        fi
        fail_count=0
        recovery_stage=1
        backoff_index=0
    else
        fail_count=$((fail_count + 1))
        last_state="unhealthy"
        log "4G 检查失败: state=$(modem_state), $PROBE_DETAIL, fail_count=$fail_count/$MAX_FAIL"

        if [ "$now" -lt "$grace_until" ]; then
            log "恢复后冷却期内 (剩余 $((grace_until - now))s)，暂不触发恢复"
            fail_count=0
        elif [ "$fail_count" -ge "$MAX_FAIL" ]; then
            if [ "$next_recovery_at" -gt "$now" ]; then
                log "恢复退避中 (剩余 $((next_recovery_at - now))s)，本轮只探测不动作"
                fail_count=0
            else
                remove_target_route_for_failover
                log "连续 $MAX_FAIL 次失败，开始恢复 (第 $recovery_stage 级)"
                if recover_once; then
                    fail_count=0
                    recovery_stage=1
                    backoff_index=0
                    grace_until=$(( $(date +%s) + GRACE_AFTER_RECOVERY ))
                    last_state="healthy"
                else
                    if [ "$recovery_stage" -lt 3 ]; then
                        recovery_stage=$((recovery_stage + 1))
                    fi
                    wait=$(backoff_seconds "$backoff_index")
                    [ "$backoff_index" -lt 2 ] && backoff_index=$((backoff_index + 1))
                    next_recovery_at=$(( $(date +%s) + wait ))
                    log "恢复失败，下次尝试间隔 ${wait}s，下次使用第 $recovery_stage 级"
                    fail_count=0
                fi
            fi
        fi
    fi

    sleep "$CHECK_INTERVAL"
done
