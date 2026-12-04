#!/usr/bin/env bash
# Start the simulator container with X11 access for this user.
#
# The container runs as UID 1000 (same as the host user) and shares the host
# network, so X clients connect through the mounted /tmp/.X11-unix socket. The
# X server identifies them by UID, so granting that UID is enough -- no
# Xauthority file needs to be mounted (GNOME/Wayland regenerates that file on
# every login, which used to break the container start).
#
# xhost ACLs are cleared when the session ends, so this runs on every start.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if command -v xhost >/dev/null 2>&1; then
    xhost "+si:localuser:#$(id -u)" >/dev/null
fi

if [ "$#" -eq 0 ]; then
    set -- up -d
fi

exec docker compose -f "$SCRIPT_DIR/compose.yaml" "$@"
