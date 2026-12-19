# ESP32-C3 USB full-speed diagnostic (experimental)

A credential-free test example using the upstream software USB host. No Wi-Fi or BLE. The original USB/IP bridge is unchanged. This diagnostic enumerates a device, sets its configuration and prints changed reports from the first suitable interrupt IN endpoint. Some Xbox controllers need an initialization sequence or a different endpoint. No reports does not establish that the USB host is broken. UART logging affects timing; this is not a latency benchmark.

Download the esp32-c3-usb-diagnostic artifact from Actions. Check SHA256SUMS.txt after extraction. Flash esp32-c3-usb-diagnostic.bin at address 0x0 using https://espressif.github.io/esptool-js/ on an ESP32-C3 with 4 MB flash. Flashing overwrites existing firmware; back up important flash contents first. Do not flash an S3.

After programming, disconnect the computer USB cable. The C3 USB-C port is now used by the gamepad. Use a separate regulated 5 V source and a USB-C OTG adapter; verify VBUS and avoid backfeeding. Follow the upstream README for the board's VBUS arrangement. For diagnostics, use a 3.3 V logic USB-to-UART adapter (common GND, adapter RX to C3 UART0 TX, typically GPIO21; verify pinout); do not connect its VCC or drive 5 V logic into GPIO. UART0 console is 115200 baud. Reboot after connecting the controller. Expect VID:PID 045e:028e or 2563:0575. To reflash, disconnect the controller and external power first, then enter ROM download mode using BOOT and RESET.

USB host is experimental. Neither Bluetooth coexistence nor rumble is tested here. GPL-3.0, same as upstream.
