#!/usr/bin/env bash
# Orange Pi competition link: persistent PC-side network and daily checks.
set -Eeuo pipefail

PROFILE_NAME="${PROFILE_NAME:-competition-board}"
HOST_CIDR="${HOST_CIDR:-192.168.1.100/24}"
BOARD_IP="${BOARD_IP:-192.168.1.101}"
BOARD_USER="${BOARD_USER:-orangepi}"
HOST_IFACE="${HOST_IFACE:-}"
SHARE_INTERNET="${SHARE_INTERNET:-yes}"
TFTP_CONTAINER="${TFTP_CONTAINER:-tftp}"

usage() {
    cat <<'EOF'
Usage: scripts/board-net-host.sh <install|start|status|ssh>

  install  Create/update a persistent NetworkManager profile (run once)
  start    Bring up the profile, start an existing TFTP container, and test it
  status   Show the selected interface, addresses, TFTP state, and board reachability
  ssh      Bring up the link and SSH to the board

Environment overrides:
  HOST_IFACE=enp4s0       PC Ethernet interface (required if auto-detection is ambiguous)
  HOST_CIDR=192.168.1.100/24
  BOARD_IP=192.168.1.101  BOARD_USER=orangepi
  SHARE_INTERNET=yes      Use NetworkManager shared mode (NAT/DHCP/DNS)
  TFTP_CONTAINER=tftp     Existing Docker TFTP container to start when present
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
    [[ "$iface" != docker* && "$iface" != br-* && "$iface" != virbr* \
        && "$iface" != veth* && "$iface" != tap* && "$iface" != tun* ]]
}

select_interface() {
    if [[ -n "$HOST_IFACE" ]]; then
        is_wired_interface "$HOST_IFACE" || die "HOST_IFACE=$HOST_IFACE is not a usable wired interface"
        printf '%s\n' "$HOST_IFACE"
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

    if (( ${#candidates[@]} == 1 )); then
        printf '%s\n' "${candidates[0]}"
        return
    fi

    if (( ${#candidates[@]} == 0 )); then
        die "no physical Ethernet interface found; connect the adapter or set HOST_IFACE"
    fi
    die "multiple Ethernet interfaces found (${candidates[*]}); rerun with HOST_IFACE=<board-facing-interface>"
}

require_nmcli() {
    command -v nmcli >/dev/null 2>&1 || die "nmcli is required (Ubuntu: sudo apt install network-manager)"
}

install_profile() {
    require_nmcli
    local iface="$1"
    local method="manual"
    [[ "$SHARE_INTERNET" == "yes" ]] && method="shared"

    if ! nmcli -t -f NAME connection show | grep -Fxq "$PROFILE_NAME"; then
        run_root nmcli connection add type ethernet ifname "$iface" con-name "$PROFILE_NAME"
    fi

    run_root nmcli connection modify "$PROFILE_NAME" \
        connection.interface-name "$iface" \
        connection.autoconnect yes \
        connection.autoconnect-priority 100 \
        ipv4.method "$method" \
        ipv4.addresses "$HOST_CIDR" \
        ipv4.gateway "" \
        ipv4.never-default yes \
        ipv6.method disabled

    run_root nmcli connection up "$PROFILE_NAME" ifname "$iface"
    echo "Persistent PC profile '$PROFILE_NAME' installed on $iface ($HOST_CIDR, method=$method)."
}

bring_up() {
    require_nmcli
    local iface="$1"
    nmcli -t -f NAME connection show | grep -Fxq "$PROFILE_NAME" || \
        die "profile '$PROFILE_NAME' is not installed; run '$0 install' first"
    run_root nmcli connection up "$PROFILE_NAME" ifname "$iface" >/dev/null
}

docker_available() {
    command -v docker >/dev/null 2>&1 || return 1
    docker info >/dev/null 2>&1 || sudo docker info >/dev/null 2>&1
}

docker_run() {
    if docker info >/dev/null 2>&1; then
        docker "$@"
    else
        sudo docker "$@"
    fi
}

start_tftp_if_present() {
    if ! docker_available; then
        echo "warning: Docker is unavailable; network is ready but TFTP was not started" >&2
        return
    fi
    if docker_run container inspect "$TFTP_CONTAINER" >/dev/null 2>&1; then
        docker_run start "$TFTP_CONTAINER" >/dev/null
        echo "TFTP container '$TFTP_CONTAINER' is running."
    else
        echo "warning: TFTP container '$TFTP_CONTAINER' does not exist; see docs/init.md" >&2
    fi
}

show_status() {
    local iface="$1"
    echo "PC interface: $iface"
    ip -br address show dev "$iface"
    if command -v nmcli >/dev/null 2>&1; then
        nmcli -f GENERAL.STATE,GENERAL.CONNECTION device show "$iface" 2>/dev/null || true
    fi
    if docker_available && docker_run container inspect "$TFTP_CONTAINER" >/dev/null 2>&1; then
        printf 'TFTP container: '
        docker_run inspect -f '{{.State.Status}}' "$TFTP_CONTAINER"
    else
        echo "TFTP container: unavailable/not created"
    fi
    if ping -c 1 -W 1 "$BOARD_IP" >/dev/null 2>&1; then
        echo "Board $BOARD_IP: reachable"
    else
        echo "Board $BOARD_IP: not reachable (it may be off or still booting)"
    fi
}

main() {
    [[ $# -eq 1 ]] || { usage; exit 2; }
    local command="$1"
    if [[ "$command" == "-h" || "$command" == "--help" || "$command" == "help" ]]; then
        usage
        return
    fi
    local iface
    iface="$(select_interface)"

    case "$command" in
        install)
            install_profile "$iface"
            show_status "$iface"
            ;;
        start)
            bring_up "$iface"
            start_tftp_if_present
            show_status "$iface"
            ;;
        status)
            show_status "$iface"
            ;;
        ssh)
            bring_up "$iface"
            exec ssh "${BOARD_USER}@${BOARD_IP}"
            ;;
        *)
            usage
            exit 2
            ;;
    esac
}

main "$@"
