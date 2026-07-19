#!/usr/bin/env bash
# Run this on the Orange Pi Linux system to persist its wired network settings.
set -Eeuo pipefail

PROFILE_NAME="${PROFILE_NAME:-competition-board}"
BOARD_CIDR="${BOARD_CIDR:-192.168.1.101/24}"
HOST_IP="${HOST_IP:-192.168.1.100}"
BOARD_IFACE="${BOARD_IFACE:-}"
DNS_SERVERS="${DNS_SERVERS:-223.5.5.5,1.1.1.1}"

usage() {
    cat <<'EOF'
Usage: scripts/board-net-device.sh <install|start|status>

Run this script on the Orange Pi Linux system. "install" is needed only once.

Environment overrides:
  BOARD_IFACE=enP3p49s0    Board Ethernet interface (if detection is ambiguous)
  BOARD_CIDR=192.168.1.101/24  HOST_IP=192.168.1.100
  DNS_SERVERS=223.5.5.5,1.1.1.1
EOF
}

die() {
    echo "error: $*" >&2
    exit 1
}

run_root() {
    if (( EUID == 0 )); then
        "$@"
    else
        sudo "$@"
    fi
}

is_wired_interface() {
    local iface="$1"
    [[ "$iface" != "lo" ]] || return 1
    [[ -e "/sys/class/net/$iface" ]] || return 1
    [[ "$(cat "/sys/class/net/$iface/type" 2>/dev/null)" == "1" ]] || return 1
    [[ ! -d "/sys/class/net/$iface/wireless" ]] || return 1
    [[ "$iface" != docker* && "$iface" != br-* && "$iface" != veth* ]]
}

select_interface() {
    if [[ -n "$BOARD_IFACE" ]]; then
        is_wired_interface "$BOARD_IFACE" || die "BOARD_IFACE=$BOARD_IFACE is not a usable wired interface"
        printf '%s\n' "$BOARD_IFACE"
        return
    fi

    local -a candidates=()
    local iface
    for iface_path in /sys/class/net/*; do
        iface="${iface_path##*/}"
        if is_wired_interface "$iface" && [[ -e "$iface_path/device" ]]; then
            candidates+=("$iface")
        fi
    done
    (( ${#candidates[@]} == 1 )) && { printf '%s\n' "${candidates[0]}"; return; }
    (( ${#candidates[@]} > 0 )) || die "no physical Ethernet interface found"
    die "multiple Ethernet interfaces found (${candidates[*]}); set BOARD_IFACE=<PC-facing-interface>"
}

require_nmcli() {
    command -v nmcli >/dev/null 2>&1 || \
        die "nmcli is required; install NetworkManager or configure a persistent netplan profile"
}

install_profile() {
    require_nmcli
    local iface="$1"
    if ! nmcli -t -f NAME connection show | grep -Fxq "$PROFILE_NAME"; then
        run_root nmcli connection add type ethernet ifname "$iface" con-name "$PROFILE_NAME"
    fi
    run_root nmcli connection modify "$PROFILE_NAME" \
        connection.interface-name "$iface" \
        connection.autoconnect yes \
        connection.autoconnect-priority 100 \
        ipv4.method manual \
        ipv4.addresses "$BOARD_CIDR" \
        ipv4.gateway "$HOST_IP" \
        ipv4.dns "$DNS_SERVERS" \
        ipv4.route-metric 500 \
        ipv6.method disabled
    run_root nmcli connection up "$PROFILE_NAME" ifname "$iface"
    echo "Persistent board profile '$PROFILE_NAME' installed on $iface ($BOARD_CIDR)."
}

bring_up() {
    require_nmcli
    local iface="$1"
    nmcli -t -f NAME connection show | grep -Fxq "$PROFILE_NAME" || \
        die "profile '$PROFILE_NAME' is not installed; run '$0 install' first"
    run_root nmcli connection up "$PROFILE_NAME" ifname "$iface" >/dev/null
}

show_status() {
    local iface="$1"
    ip -br address show dev "$iface"
    ip route show
    if ping -c 1 -W 1 "$HOST_IP" >/dev/null 2>&1; then
        echo "PC $HOST_IP: reachable"
    else
        echo "PC $HOST_IP: not reachable"
    fi
}

main() {
    [[ $# -eq 1 ]] || { usage; exit 2; }
    if [[ "$1" == "-h" || "$1" == "--help" || "$1" == "help" ]]; then
        usage
        return
    fi
    local iface
    iface="$(select_interface)"
    case "$1" in
        install) install_profile "$iface"; show_status "$iface" ;;
        start) bring_up "$iface"; show_status "$iface" ;;
        status) show_status "$iface" ;;
        *) usage; exit 2 ;;
    esac
}

main "$@"
