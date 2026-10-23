#!/bin/bash
# Attach the board's device on Linux/WSL: tools/attach.sh <ip>
U=$(ls /usr/lib/linux-tools/*/usbip 2>/dev/null | head -1)
[ -n "$U" ] || { echo "usbip not found"; exit 1; }
modprobe vhci-hcd
# stale ports (they stay around after the board reboots)
for p in $($U port 2>/dev/null | sed -n 's/^Port \([0-9]*\):.*/\1/p'); do
    $U detach -p "$p"
done
sleep 1
$U list -r "$1"
$U attach -r "$1" -b 1-1
sleep 4
$U port
ls -l /dev/ttyACM* 2>&1
