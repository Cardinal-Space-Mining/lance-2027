#!/bin/bash
# Runs in the container, started by motors_container: makes a CAN interface of
# each CANable that the Mac serves, joins the Mac's ROS, and runs the command.
#
#   CAN_BRIDGES    "canable_C=192.168.64.1:47003 ...", from canable_serve.py
#   ROOT           this repository, at the same path as on the Mac
#   OWN_ADDRESS    a fixed address beside the one that `container` hands out,
#                  which is another one at every start
set -euo pipefail

# The container has a new MAC address at every start, and the Mac would go on
# sending to the last one for up to 20 minutes unless it is told.
announce() {
    python3 - "$1" "$2" <<'PYTHON'
import socket, struct, sys
interface, address = sys.argv[1], socket.inet_aton(sys.argv[2])
with socket.socket(socket.AF_PACKET, socket.SOCK_RAW) as link:
    link.bind((interface, 0))
    own = link.getsockname()[4]
    for operation, target in ((1, b'\0' * 6), (2, b'\xff' * 6)):
        link.send(
            b'\xff' * 6 + own + struct.pack('!H', 0x0806)
            + struct.pack('!HHBBH', 1, 0x0800, 6, 4, operation)
            + own + address + target + address)
PYTHON
}

bringUp() {
    local interface="$1" address="$2" terminal="/run/$1.tty"
    python3 "$ROOT/src/motors/container/pty_tcp_bridge.py" \
        "${address%:*}" "${address##*:}" "$terminal" &
    for _ in $(seq 310); do [[ -L "$terminal" ]] && break; sleep 0.1; done
    if [[ ! -L "$terminal" ]]; then
        echo "[motors] $interface: nothing is served at $address" >&2
        exit 1
    fi

    local device
    device="$(readlink "$terminal")"
    slcand -o -c -s8 "${device#/dev/}" "$interface"
    for _ in $(seq 50); do
        ip link show "$interface" >/dev/null 2>&1 && break
        sleep 0.1
    done
    ip link set "$interface" type can bitrate 1000000
    ip link set "$interface" up
    ip link set "$interface" txqueuelen 1000
    echo "[motors] $interface comes from $address"
}

ip addr add "$OWN_ADDRESS/24" dev eth0
announce eth0 "$OWN_ADDRESS"

for bridge in ${CAN_BRIDGES:-}; do
    bringUp "${bridge%%=*}" "${bridge#*=}"
done

set +u  # ROS reads variables that don't exist
. /opt/ros/lyrical/setup.bash
. "$ROOT/build-container/install/local_setup.bash"
set -u
exec "$@"
