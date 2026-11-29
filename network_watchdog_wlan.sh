#!/bin/bash
# 网络看门狗 (wlan0/WiFi版)
#   假活特征：接口 UP、有 IP、但出口不通
#   恢复手段（逐级升级）：
#     L1: nmcli device wifi rescan → 匹配已保存 profile 并重连
#     L2: 断开后匹配已保存 profile 并重连
#     L3: ip link down/up → 内核层重置接口
#     L4: rfkill block/unblock → 硬件层重置（最后手段）

TARGET_IP="121.40.57.48"
INTERFACE="wlan0"
MAX_FAIL=2
CHECK_INTERVAL=5
NMCLI_TIMEOUT=6
CONNECT_READY_WAIT=8
SCAN_SETTLE_SECONDS=1
READY_POLL_SECONDS=1
PING_COUNT=1
PING_TIMEOUT=2

# 各级恢复的冷却计数（避免频繁核弹级恢复）
L4_COOLDOWN=6       # 6 轮 × 5s = 30 秒后才允许再次 L4
l4_cooldown_remain=0

log() { echo "[$(date '+%Y-%m-%d %H:%M:%S')] $1"; }

get_ip() {
    ip addr show "$INTERFACE" 2>/dev/null | grep -oP 'inet \K[\d.]+' | head -1
}

get_ssid() {
    nmcli -t -f GENERAL.CONNECTION device show "$INTERFACE" 2>/dev/null | cut -d: -f2-
}

get_state() {
    nmcli -g GENERAL.STATE device show "$INTERFACE" 2>/dev/null | tail -1
}

get_gateway() {
    nmcli -g IP4.GATEWAY device show "$INTERFACE" 2>/dev/null | head -1
}

has_local_wifi_link() {
    local gateway ip
    ip=$(get_ip)
    gateway=$(get_gateway)
    [ "$(get_state)" = "100 (connected)" ] || return 1
    [ -n "$ip" ] || return 1
    [ -n "$gateway" ] && [ "$gateway" != "--" ] || return 1
    ip route get "$gateway" 2>/dev/null | grep -q "dev $INTERFACE"
}

get_saved_wifi_profiles() {
    nmcli -t -f NAME,TYPE connection show 2>/dev/null |
        awk -F: '$2 == "802-11-wireless" { print $1 }'
}

get_profile_ssid() {
    nmcli -g 802-11-wireless.ssid connection show "$1" 2>/dev/null | head -1
}

get_profile_priority() {
    nmcli -g connection.autoconnect-priority connection show "$1" 2>/dev/null | head -1
}

is_scanned_ssid() {
    local target_ssid="$1"
    nmcli -t -f SSID device wifi list ifname "$INTERFACE" 2>/dev/null |
        awk -v target="$target_ssid" '$0 == target { found=1 } END { exit(found ? 0 : 1) }'
}

connect_saved_wifi_profiles() {
    local profile profile_ssid priority visible
    local attempted=0
    local matched=0
    local profiles

    profiles=$(while IFS= read -r profile; do
        [ -n "$profile" ] || continue
        profile_ssid=$(get_profile_ssid "$profile")
        [ -n "$profile_ssid" ] || continue
        priority=$(get_profile_priority "$profile")
        priority=${priority:-0}
        visible=0
        is_scanned_ssid "$profile_ssid" && visible=1
        printf '%s\t%s\t%s\t%s\n' "$visible" "$priority" "$profile" "$profile_ssid"
    done < <(get_saved_wifi_profiles) | sort -t $'\t' -k1,1nr -k2,2nr -k3,3)

    while IFS=$'\t' read -r visible priority profile profile_ssid; do
        [ -n "$profile" ] || continue
        matched=1

        if [ "$profile" = "$(get_ssid)" ] && has_local_wifi_link; then
            log "保持当前 WiFi 连接: $profile (SSID: $profile_ssid)"
            return 0
        fi

        if [ "$visible" -ne 1 ]; then
            log "跳过不可见的历史 WiFi: $profile (SSID: $profile_ssid)"
            continue
        fi

        attempted=1
        log "尝试连接可见的历史 WiFi: $profile (SSID: $profile_ssid, priority: $priority)"
        if timeout "$NMCLI_TIMEOUT" nmcli connection up "$profile" ifname "$INTERFACE" 2>/dev/null; then
            log "已发起连接: $profile"
            if wait_for_wifi_ready "$CONNECT_READY_WAIT"; then
                return 0
            fi
            log "连接未在 ${CONNECT_READY_WAIT}s 内就绪: $profile，继续尝试其他历史 WiFi"
        fi
        log "连接失败: $profile，继续尝试其他历史 WiFi"
    done <<< "$profiles"

    if [ "$matched" -eq 0 ]; then
        log "没有已保存的无线连接 profile"
    elif [ "$attempted" -eq 0 ]; then
        log "扫描结果中没有可连接的历史 WiFi，等待 NetworkManager 后续自动连接"
    fi
    return 1
}

# 等待 WiFi 完全就绪：接口 UP → 已关联 SSID → 拿到 IP → ping 通
# 参数: $1 = 最大等待秒数 (默认 60)
wait_for_wifi_ready() {
    local max_wait="${1:-60}"
    local waited=0

    log "等待 WiFi 就绪 (最多 ${max_wait}s)..."

    # Step 1: 等接口 UP
    while [ "$waited" -lt "$max_wait" ]; do
        if ip link show "$INTERFACE" 2>/dev/null | grep -q ",UP" ; then
            log "接口 $INTERFACE 已 UP (+${waited}s)"
            break
        fi
        sleep "$READY_POLL_SECONDS"
        waited=$((waited + READY_POLL_SECONDS))
    done

    if [ "$waited" -ge "$max_wait" ]; then
        log "超时: 接口未 UP"
        return 1
    fi

    # Step 2: 等 NM 关联 AP（SSID 非空）
    while [ "$waited" -lt "$max_wait" ]; do
        local ssid
        ssid=$(get_ssid)
        if [ -n "$ssid" ] && [ "$ssid" != "--" ]; then
            log "已关联 SSID: $ssid (+${waited}s)"
            break
        fi
        sleep "$READY_POLL_SECONDS"
        waited=$((waited + READY_POLL_SECONDS))
    done

    if [ "$waited" -ge "$max_wait" ]; then
        log "超时: 未关联 AP"
        return 1
    fi

    # Step 3: 等拿到 IP
    while [ "$waited" -lt "$max_wait" ]; do
        local ip
        ip=$(get_ip)
        if [ -n "$ip" ]; then
            log "已获取 IP: $ip (+${waited}s)"
            break
        fi
        sleep "$READY_POLL_SECONDS"
        waited=$((waited + READY_POLL_SECONDS))
    done

    if [ "$waited" -ge "$max_wait" ]; then
        log "超时: 未获取 IP"
        return 1
    fi

    return 0
}

# L1: 软恢复 —— 重新扫描 WiFi
do_l1_recovery() {
    log "[L1] 重新扫描并匹配历史 WiFi"
    timeout "$NMCLI_TIMEOUT" nmcli device wifi rescan ifname "$INTERFACE" 2>/dev/null || true
    sleep "$SCAN_SETTLE_SECONDS"
    connect_saved_wifi_profiles || true
}

# L2: 中恢复 —— 用已保存的连接配置重新激活
do_l2_recovery() {
    log "[L2] 断开 $INTERFACE，并按历史 WiFi 配置重新连接"
    nmcli device disconnect "$INTERFACE" 2>/dev/null || true
    sleep "$SCAN_SETTLE_SECONDS"
    timeout "$NMCLI_TIMEOUT" nmcli device wifi rescan ifname "$INTERFACE" 2>/dev/null || true
    sleep "$SCAN_SETTLE_SECONDS"
    connect_saved_wifi_profiles || true
}

# L3: 硬恢复 —— 内核层 down/up
do_l3_recovery() {
    log "[L3] down/up $INTERFACE"
    ip link set "$INTERFACE" down 2>/dev/null || true
    sleep "$SCAN_SETTLE_SECONDS"
    ip link set "$INTERFACE" up 2>/dev/null || true
    timeout "$NMCLI_TIMEOUT" nmcli device wifi rescan ifname "$INTERFACE" 2>/dev/null || true
    sleep "$SCAN_SETTLE_SECONDS"
    connect_saved_wifi_profiles || true
}

# L4: 核恢复 —— rfkill 硬件重置
do_l4_recovery() {
    if [ "$l4_cooldown_remain" -gt 0 ]; then
        log "[L4] 冷却中 (剩余 $l4_cooldown_remain 轮)，跳过，回退到 L3"
        do_l3_recovery
        return
    fi

    log "[L4] rfkill 硬件重置 WiFi"
    rfkill block wifi 2>/dev/null || true
    sleep "$SCAN_SETTLE_SECONDS"
    rfkill unblock wifi 2>/dev/null || true

    sleep 2
    timeout "$NMCLI_TIMEOUT" nmcli device wifi rescan ifname "$INTERFACE" 2>/dev/null || true
    sleep "$SCAN_SETTLE_SECONDS"
    connect_saved_wifi_profiles || true

    l4_cooldown_remain=$L4_COOLDOWN
}

# 验证恢复结果
verify() {
    if ping -c 1 -W "$PING_TIMEOUT" -I "$INTERFACE" "$TARGET_IP" > /dev/null 2>&1; then
        log "恢复成功，网络已通"
        return 0
    else
        local ip ssid
        ip=$(get_ip)
        ssid=$(get_ssid)
        log "恢复后仍不通 (SSID: ${ssid:-无}, IP: ${ip:-无})"
        return 1
    fi
}

log "看门狗启动，监控 $INTERFACE → $TARGET_IP (间隔=${CHECK_INTERVAL}s, 阈值=${MAX_FAIL}次)"

fail_count=0
level=1

while true; do
    # 冷却递减
    if [ "$l4_cooldown_remain" -gt 0 ]; then
        l4_cooldown_remain=$((l4_cooldown_remain - 1))
    fi

    # 检查接口是否存在且 UP
    if ! ip link show "$INTERFACE" 2>/dev/null | grep -q ",UP" ; then
        fail_count=$((fail_count + 1))
        SSID=$(get_ssid)
        log "$INTERFACE 未 UP，SSID: ${SSID:-无} (fail_count=$fail_count/$MAX_FAIL)"

        if [ "$fail_count" -ge "$MAX_FAIL" ]; then
            log "接口持续 DOWN，尝试 L3 恢复"
            do_l3_recovery
            verify || log "L3 未恢复，下次尝试升级"
            fail_count=0
            level=1
        fi
        sleep "$CHECK_INTERVAL"
        continue
    fi

    # 尝试 ping 目标
    if ping -c "$PING_COUNT" -W "$PING_TIMEOUT" -I "$INTERFACE" "$TARGET_IP" > /dev/null 2>&1; then
        if [ "$fail_count" -gt 0 ]; then
            log "网络恢复，fail_count=$fail_count → 0"
        fi
        fail_count=0
        level=1
    else
        fail_count=$((fail_count + 1))
        OLD_IP=$(get_ip)
        SSID=$(get_ssid)
        log "ping $TARGET_IP 失败，SSID: ${SSID:-无}, IP: ${OLD_IP:-无} (fail_count=$fail_count/$MAX_FAIL, level=$level)"

        if [ "$fail_count" -ge "$MAX_FAIL" ]; then
            if has_local_wifi_link; then
                log "WiFi 已关联且本地链路正常，目标服务器暂时不可达，跳过重连 (SSID: ${SSID:-无}, IP: ${OLD_IP:-无})"
                fail_count=0
                level=1
                sleep "$CHECK_INTERVAL"
                continue
            fi

            log "连续 $MAX_FAIL 次失败，开始恢复流程 (当前等级: L$level)"

            case $level in
                1) do_l1_recovery ;;
                2) do_l2_recovery ;;
                *) do_l3_recovery ;;
            esac

            if verify; then
                level=1
            else
                # 逐级升级
                case $level in
                    1) level=2 ; log "L1 未恢复，下次升级至 L2" ;;
                    2) level=3 ; log "L2 未恢复，下次升级至 L3" ;;
                    *) log "L3 未恢复，尝试 L4（如有冷却则回退 L3）"
                       do_l4_recovery
                       verify && level=1 || log "L4 仍未恢复，继续监控"
                       level=1 ;;
                esac
            fi
            fail_count=0
        fi
    fi

    sleep "$CHECK_INTERVAL"
done
