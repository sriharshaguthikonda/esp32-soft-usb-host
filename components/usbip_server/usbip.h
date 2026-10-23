#pragma once
// USB/IP server (tcp/3240) for a device on the software USB host: busid 1-1, one client.
// Client: Linux `usbip attach -r <ip> -b 1-1`.
#include <stdbool.h>

void usbip_start(void);
bool usbip_attached(void);
extern volatile int g_urb_count, g_urb_bytes; // URBs held in memory (diagnostics)
