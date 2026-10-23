#pragma once
// Library console: output and command registration. The application plugs in its own console with
// uh_console_bind(); until then output goes to printf and commands are queued and handed over on bind.
#include <stdbool.h>

typedef void (*uh_cmd_fn)(int argc, char **argv);

typedef struct {
    void (*printf)(const char *fmt, ...);
    void (*hexdump)(const void *data, int len);
    void (*cmd_register)(const char *name, const char *help, uh_cmd_fn fn);
    // USB pins were handed to the host: the USB-Serial-JTAG console stops working, so output to it must be off.
    void (*usb_console)(bool enable);
} uh_console_t;

void uh_console_bind(const uh_console_t *c);

void uh_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void uh_hexdump(const void *data, int len);
void uh_cmd_register(const char *name, const char *help, uh_cmd_fn fn);
void uh_usb_console(bool enable);
