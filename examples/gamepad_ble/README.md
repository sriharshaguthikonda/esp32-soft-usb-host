# Experimental C3 Xbox BLE bridge

Flash esp32-c3-xbox-ble.bin at 0x0 on a 4 MB ESP32-C3 only. Disconnect the gamepad and external supply while programming. Existing firmware is overwritten. Use the upstream README for safe 5 V VBUS wiring, external regulated power and OTG. Do not backfeed the PC or connect 5 V to GPIO. After reboot pair ZEB C3 Xbox in Windows Bluetooth settings and use the wired pad in Xbox 360 mode (045e:028e). Test buttons, sticks, triggers and D-pad in gamepad tester. BLE advertising works independently of USB input; pairing alone does not prove bridge operation.

Native ESP-IDF BLE HID, Series X-style descriptor. Windows XInput recognition is unverified. Rumble is not implemented yet. USB timing with BLE enabled is experimental. A one-second valid-report timeout releases controls, which may affect pads that only send reports when state changes. UART0 115200 logs available with an external 3.3 V logic adapter. Diagnostic image remains available separately. No Wi-Fi or network credentials. GPL-3.0 with MIT descriptor attribution.

This build includes the validated EP0 USB enumeration and receive-window fixes from `fix/c3-diag-enumeration-ota`. Firmware accepts only complete 20-byte Xbox 360 input reports, to avoid acting on truncated data. The decoder has a native regression test using a captured live report.

**Important:** This BLE image uses a single-app partition layout. Its merged BIN is for a fresh USB flash at address 0, **not** an app-only Wi-Fi OTA upload. Flashing it replaces the diagnostic Wi-Fi updater. The BLE bridge itself does not yet offer OTA; restore the diagnostic merged image at address 0 if you need those Wi-Fi tests. A successful compile does not establish that BLE remains stable while software USB is active.
