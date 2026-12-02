#!/usr/bin/env bash
# Install/check host kernel limits. Does not stop or restart any ROS process.
set -euo pipefail

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source_conf="$project_root/config/sysctl/90-realman-dds.conf"
installed_conf="/etc/sysctl.d/90-realman-dds.conf"

check_limits() {
  local key separator required current failed=0
  while read -r key separator required; do
    [[ -z "$key" || "$key" == \#* ]] && continue
    current="$(sysctl -n "$key")"
    printf '%s = %s bytes (required >= %s)\n' "$key" "$current" "$required"
    if (( current < required )); then
      failed=1
    fi
  done < "$source_conf"
  return "$failed"
}

case "${1:-check}" in
  check)
    check_limits
    ;;
  apply)
    if (( EUID != 0 )); then
      echo 'Run with sudo: sudo bash scripts/configure_dds_buffers.sh apply' >&2
      exit 1
    fi
    install -m 0644 "$source_conf" "$installed_conf"
    sysctl -p "$installed_conf"
    check_limits
    echo 'Kernel limits applied and persisted; recreate ROS processes to resize DDS sockets.'
    ;;
  *)
    echo 'usage: configure_dds_buffers.sh [check|apply]' >&2
    exit 2
    ;;
esac
