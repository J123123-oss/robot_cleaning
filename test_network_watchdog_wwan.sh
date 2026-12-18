#!/bin/bash
# Git Bash/Linux 离线模拟。所有外部网络命令均由 bounded 拦截。
cd "$(dirname "$0")" || exit 1
source ./network_watchdog_wwan.sh || exit 1
log() { :; }
check() {
    local title=$1
    shift
    if ! "$@"; then
        echo "FAIL $title: $* L$level $link actions=$events" >&2
        exit 1
    fi
    echo "PASS $title"
}
reset_case() {
    SECONDS=0
    init_monitor
    nm=100 mm=connected id=2 data=wwan0 active=no route=present
    target=1 public=1 backup=1 replies=0 query=0 mm_query=0
    events="" down=0 up=0 enable=0 reset=0
}
bounded() {
    shift
    case "$*" in
        "ss "*) case $active in yes) echo connected;; unknown) return 124;; esac ;;
        "nmcli -g GENERAL.STATE"*) (( query == 0 )) || return 124; echo "$nm" ;;
        "nmcli -g GENERAL.IP-IFACE"*) echo "$data" ;;
        "nmcli -g GENERAL.UDI"*) echo "/Modem/$id" ;;
        "mmcli -m "*" -K") (( mm_query == 0 )) || return 124; echo "modem.generic.state : $mm" ;;
        "ip -4 -o addr"*) echo "3: wwan0 inet 10.0.0.1/24" ;;
        "ip -4 route show default dev"*) echo "default via 1.2.3.4 dev wwan0" ;;
        "ip -4 route show default") echo "default via 1 dev wlan0" ;;
        "ip -4 route show"*) if [[ $route == present ]]; then echo "target via 1.2.3.4 dev wwan0 src 10.0.0.1 metric 50"; fi ;;
        "ip route del"*) events+=del,; route=missing ;;
        "ip route replace"*) events+=add,; route=present ;;
        python3*" wlan0 "*) return "$backup" ;;
        python3*" $TARGET_IP $TARGET_PORT") return "$target" ;;
        python3*" 53") return "$public" ;;
        ping*) echo "3 packets transmitted, $replies received, 0% packet loss" ;;
        *) echo "unexpected $*" >&2; return 88 ;;
    esac
}
action() {
    case "$*" in
        *"connection down"*) events+=down,; if (( !down )); then nm=30; fi; return "$down" ;;
        *"connection up"*) events+=up,; return "$up" ;;
        *--disable) events+=disable, ;;
        *--enable) events+=enable,; return "$enable" ;;
        *ModemManager.service) events+=manager, ;;
        *--reset) events+=reset,; return "$reset" ;;
        *frpc.service) events+=frpc, ;;
        *) echo "unexpected action $*" >&2; exit 1 ;;
    esac
}
ticks() { local i; for ((i=0;i<$1;i++)); do tick; done; return 0; }

reset_case
target=0 route=missing
ticks 5
check grace test -z "$events"
SECONDS=150 active=yes
ticks 5
check tunnel_no_route test -z "$events"
target=1 backup=0
ticks 5
check tunnel_probe_failure test -z "$events"
active=unknown
tick
check ss_timeout test -z "$events"

reset_case
SECONDS=130 public=0
ticks 5
check public_tcp test "$link/$events/$frp_fail" = public//5
public=1 replies=2
tick
check public_ping test "$link" = public
query=124
ticks 5
check nm_timeout test "$link/$fail_count" = unknown/0
query=0 replies=0 target=2
tick
check bind_error test "$link" = unknown

reset_case
SECONDS=130 target=0 route=missing
tick
check transient test -z "$events"
ticks 2
check stable_route test "$events" = add,
ticks 2
check missing_session test "$events" = add,frpc,
ticks 3
check frp_cooldown test "$events" = add,frpc,

reset_case
SECONDS=130 nm=40 mm=searching data=--
ticks 5
check registering test -z "$events"
SECONDS=$registration_until
tick
check actual_redial test "$events" = down,up,
nm=40
SECONDS=$dial_until
tick
check no_repeat_registration test "$events" = down,up,disable,enable,up,
SECONDS=$dial_until
tick
check manager test "$events" = down,up,disable,enable,up,manager,
SECONDS=$stage_until
tick
check reset test "$events" = down,up,disable,enable,up,manager,reset,
end=$stage_until
mm_query=124
tick
check query_not_enumeration test "$reset_id" = 2
mm_query=0 mm=registered nm=30 id=3
tick
check new_modem test -z "$reset_id"
check stage_budget test "$stage_until" = "$end"
SECONDS=$end
tick
saved=$events
check exhaustion test "$cooldown_until" -gt "$SECONDS"
tick
check cooldown test "$events" = "$saved"
data=wwan0 nm=100 target=0 active=yes
ticks 2
check partial test "$offline_since" -ge 0
tick
check stable test "$cooldown_until/$offline_since" = 0/-1

reset_case
SECONDS=130 down=124
ticks 5
check failed_down test "$events" = down,
enable=1
tick
check enable_failed test "$events" = down,disable,enable,
enable=0
tick
check enable_retry test "$events" = down,disable,enable,enable,up,

reset_case
SECONDS=130 up=1 backup=0
ticks 5
check backup test "$events" = del,down,up,
tick
check rejected_up test "$events" = del,down,up,disable,enable,up,

reset_case
SECONDS=130 data=cdc-wdm0 nm=30 mm=registered
ticks 5
check control_port test "$events" = up,
nm=100
tick
check contradictory_state test "$link" = unknown

reset_case
SECONDS=130 nm=40 mm=searching data=--
ticks 5
active=yes
SECONDS=$registration_until
tick
check session_before_redial test -z "$events"
