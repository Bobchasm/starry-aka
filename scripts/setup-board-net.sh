#!/usr/bin/env bash
set -euo pipefail

BOARD_IP="${BOARD_IP:-192.168.137.250/24}"
GATEWAY="${GATEWAY:-192.168.137.1}"
DNS1="${DNS1:-223.5.5.5}"
DNS2="${DNS2:-8.8.8.8}"
PING_INTERNET="${PING_INTERNET:-1}"

detect_iface() {
  if [[ -n "${IFACE:-}" ]]; then
    echo "${IFACE}"
    return
  fi

  if [[ -d /sys/class/net/enP3p49s0 ]]; then
    echo "enP3p49s0"
    return
  fi

  for path in /sys/class/net/*; do
    local name
    name="$(basename "${path}")"
    case "${name}" in
      lo|docker*|br-*|veth*|wlan*|wl*) continue ;;
    esac
    echo "${name}"
    return
  done

  echo "ERROR: no usable network interface found; set IFACE=<name>" >&2
  exit 1
}

run_root() {
  if [[ "${EUID}" -eq 0 ]]; then
    "$@"
  else
    sudo "$@"
  fi
}

IFACE="$(detect_iface)"

echo "Configuring board network:"
echo "  iface   : ${IFACE}"
echo "  address : ${BOARD_IP}"
echo "  gateway : ${GATEWAY}"
echo "  dns     : ${DNS1}, ${DNS2}"

run_root ip link set "${IFACE}" up
run_root ip addr flush dev "${IFACE}"
run_root ip addr add "${BOARD_IP}" dev "${IFACE}"
run_root ip route flush default
run_root ip route add default via "${GATEWAY}" dev "${IFACE}"
printf "nameserver %s\nnameserver %s\n" "${DNS1}" "${DNS2}" | run_root tee /etc/resolv.conf >/dev/null

echo "Testing gateway..."
ping -c 3 "${GATEWAY}"

if [[ "${PING_INTERNET}" == "1" ]]; then
  echo "Testing internet..."
  ping -c 3 "${DNS2}"
fi

echo "Board network is ready."
