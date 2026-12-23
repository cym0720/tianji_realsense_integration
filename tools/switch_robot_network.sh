#!/usr/bin/env bash
# MD: keep robot Ethernet profiles separate and retain Wi-Fi as default route.
set -euo pipefail

interface=enp131s0
tianji=tianji-192
other=netplan-enp131s0

case "${1:-status}" in
  tianji)
    if ! nmcli -g connection.uuid connection show "$tianji" >/dev/null 2>&1; then
      sudo nmcli connection add type ethernet ifname "$interface" con-name "$tianji" \
        connection.autoconnect no ipv4.method manual ipv4.addresses 192.168.1.188/24 \
        ipv4.never-default yes ipv6.method disabled
    fi
    sudo nmcli connection up "$tianji" ifname "$interface"
    ;;
  other)
    # Activate the existing 10.42.0.111 profile without changing its settings.
    sudo nmcli connection up "$other" ifname "$interface"
    ;;
  status)
    nmcli -f DEVICE,TYPE,STATE,CONNECTION device status
    ip -4 -br addr show dev "$interface"
    ;;
  *)
    echo "Usage: $0 [tianji|other|status]" >&2
    exit 2
    ;;
esac
