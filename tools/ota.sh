#!/bin/bash
# Update over Wi-Fi: tools/ota.sh <ip> [firmware file]
# Default - the example build: examples/usbip_bridge/build/usbip_bridge.bin
set -e
BIN=${2:-"$(dirname "$0")/../examples/usbip_bridge/build/usbip_bridge.bin"}
curl -sS --max-time 90 --data-binary @"$BIN" "http://$1:8080/ota"
echo
