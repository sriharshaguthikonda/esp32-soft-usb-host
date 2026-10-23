# esp32-soft-usb-host

**Software USB Full Speed (12 Mbit/s) host for the ESP32-C3, which has no USB host hardware, plus a USB/IP
server on top of it.** Plug a USB device into the board's own USB-C connector and use it from a PC over
Wi-Fi as if it were attached locally.

## Features

- Full Speed devices (12 Mbit/s): control, bulk and interrupt transfers; enumeration, DATA0/DATA1 toggling.
- USB/IP server (tcp/3240): the Linux client `usbip attach` makes the device look like an ordinary local USB device.
- Tested with:
  - **Flipper Zero** (CDC): PC -> device ~120 KB/s, device -> PC ~53 KB/s (beyond that the Flipper itself is the limit);
  - **HP DeskJet F2180** all-in-one: printing via CUPS + HPLIP (up to ~370 KB/s while the printer accepts data,
    after that its mechanics are the limit) and scanning via SANE hpaio (A4, 300 dpi, color in ~44 s).
- Uses the **stock USB-C connector** of the C3 Super Mini - no extra wires to D+/D-.

## Limitations

- **ESP32-C3 only** (GPSPI2 + GDMA, the native USB pins, pull resistors via USB-Serial-JTAG).
- Full Speed only: Low Speed (keyboards, mice) and High Speed are not supported, neither are hubs.
- No isochronous transfers; one device, one USB/IP client.
- While the pins are owned by the host, USB-Serial-JTAG (console and flashing over USB) does not work -
  the console runs over TCP (port 23) and updates go over Wi-Fi (OTA). The `jtag` command returns the pins.

## Hardware (C3 Super Mini)

1. Power the board through the **5V/GND pins** (the USB-C port is taken by the device).
2. VBUS on the connector must carry 5 V: self-powered devices (e.g. printers) do not enable their D+ pull-up
   without VBUS. Check with a multimeter; if there is a diode between VBUS and 5V, it has to be bridged.
3. Connect the device through an OTG adapter: USB-C (male) -> USB-A (female).
4. Do not power the board from a device through a VBUS loop (a Flipper's 5V via VBUS used to brown out the
   board); a Flipper works fine when it powers the board from its 3V3 pin.
5. A 220-470 uF electrolytic capacitor on 5V near the board helps: connecting VBUS causes a voltage dip.

## How it works

- **PHY**: GPSPI2 in dual-line half-duplex mode at 80 MHz, routed through the GPIO matrix to the USB pins:
  D+ = GPIO19 (FSPID), D- = GPIO18 (FSPIQ). One USB bit = 20/3 SPI clocks. A transaction is DOUT (the host
  packet) immediately followed by DIN (capturing the response); timing is kept by the hardware + GDMA, so
  Wi-Fi and interrupts do not interfere.
- On the C3, DOUT and DIN share one length register (`ms_data_bitlen`), so the packet is placed at the end of DOUT.
- **The ACK to device data** must be sent within ~16 bit times - impossible in software. IN is done in two
  passes: (1) IN without ACK - learn the packet length and response timing; (2) a segmented transaction (SCT):
  IN + capture exactly up to the end of the packet, then the ACK as the next segment, timed by hardware.
  The SCT format used by ESP-IDF breaks the second segment on the C3, so a compact CONF buffer is used
  (as in LovyanGFX PR #930).
- **Codec**: rendering three bits at a time from a table (3 bits = 20 clocks = 5 bytes), a fast decoder that
  works on D+ in 32-clock words; a fast OUT encoder (bit stuffing per byte, NRZI via prefix XOR) is checked
  against the reference encoder at every boot and is enabled only if they match byte for byte.
- **Pipelining**: while DMA is on the bus, the CPU decodes the previous packet (IN) or prepares the next one
  (OUT); several packets of one endpoint are sent per bus lock.
- **USB/IP**: a URB queue where a NAK on one endpoint does not block the others; bulk OUT is acknowledged early
  (write-behind) from a static block pool, and a device error is reported on the next URB; the tail of an IN
  packet that does not fit into a small URB is handed to the next URB (HPLIP reads MLC headers 6 bytes at a
  time, while the device, given the network latency, has already appended data to the same packet).
- **Debugging without a logic analyzer**: RMT RX listens on the same pins (`st map`, `st gap`), a timed event
  trace (`trace`), and a panic report kept in RTC memory (`panic`).

## Layout

```
components/soft_usb_host   USB host: usb_phy (SPI+GDMA), usb_line (codec), usb_host (transactions,
                           enumeration, console commands), self-tests, trace
components/usbip_server    USB/IP server
examples/usbip_bridge      firmware: Wi-Fi, TCP console (port 23), OTA, USB/IP
tools/                     attach.sh (Linux client), console.py, ota.sh, Flipper Zero benchmarks
```

## Building the example

ESP-IDF v5.5:

```
cd examples/usbip_bridge
cat > sdkconfig.defaults.local <<EOF
CONFIG_C3U_WIFI_SSID="my-wifi"
CONFIG_C3U_WIFI_PASS="password"
CONFIG_C3U_WIFI_COUNTRY="DE"      # optional: allowed Wi-Fi channels
EOF
idf.py set-target esp32c3
idf.py build flash        # the first time over USB, while the pins belong to USB-Serial-JTAG
../../tools/ota.sh <ip>   # afterwards over Wi-Fi (POST /ota on port 8080)
```

Console: `telnet <ip> 23` or `python tools/console.py <ip> "enum" "stat"`.
`auto 1` makes the firmware take the pins and enumerate the device right at boot.

## Connecting from Linux

```
sudo modprobe vhci-hcd
sudo usbip list -r <ip>
sudo usbip attach -r <ip> -b 1-1      # or tools/attach.sh <ip>
```

## Using the library in your project

```c
#include "usb_host.h"
#include "uh_console.h"

uh_console_t con = { .printf = my_printf, .cmd_register = my_cmd_register };
uh_console_bind(&con);          // optional: otherwise output goes to printf and commands are not registered
uh_init();
if (uh_enumerate() == UH_OK) {
    uint8_t buf[64]; int n;
    uh_bulk_in(1, buf, sizeof(buf), &n, 1000);   // g_dev holds descriptors, endpoints, toggles
}
```

## License

GPL-3.0, see [LICENSE](LICENSE).
