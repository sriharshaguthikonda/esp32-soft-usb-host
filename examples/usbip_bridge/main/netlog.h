#pragma once
#include <stdarg.h>
#include <stdbool.h>

// Simple TCP console (port 23): ESP_LOG output is mirrored there, lines from the client are commands.
// Needed because the board's built-in USB is taken by the host and there is no USB console.

typedef void (*cmd_fn_t)(int argc, char **argv);

void netlog_start(void);
void cmd_register(const char *name, const char *help, cmd_fn_t fn);
void con_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void con_hexdump(const void *data, int len);
// Mirror output to stdout (USB-Serial-JTAG). Turned off when the USB pins are handed to the host.
void netlog_stdout(bool enable);
