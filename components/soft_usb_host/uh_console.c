#include "uh_console.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define MAX_PENDING 48

static uh_console_t s_con;
static struct {
    const char *name, *help;
    uh_cmd_fn fn;
} s_pending[MAX_PENDING];
static int s_npending;

void uh_console_bind(const uh_console_t *c)
{
    s_con = *c;
    if (s_con.cmd_register) {
        for (int i = 0; i < s_npending; i++) {
            s_con.cmd_register(s_pending[i].name, s_pending[i].help, s_pending[i].fn);
        }
        s_npending = 0;
    }
}

void uh_printf(const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (s_con.printf) {
        s_con.printf("%s", buf);
    } else {
        fputs(buf, stdout);
    }
}

void uh_hexdump(const void *data, int len)
{
    if (s_con.hexdump) {
        s_con.hexdump(data, len);
        return;
    }
    const unsigned char *p = data;
    for (int i = 0; i < len; i += 16) {
        char line[64];
        int o = 0;
        for (int j = i; j < i + 16 && j < len; j++) {
            o += snprintf(line + o, sizeof(line) - o, "%02x ", p[j]);
        }
        uh_printf("  %04x: %s\r\n", i, line);
    }
}

void uh_cmd_register(const char *name, const char *help, uh_cmd_fn fn)
{
    if (s_con.cmd_register) {
        s_con.cmd_register(name, help, fn);
    } else if (s_npending < MAX_PENDING) {
        s_pending[s_npending].name = name;
        s_pending[s_npending].help = help;
        s_pending[s_npending].fn = fn;
        s_npending++;
    }
}

void uh_usb_console(bool enable)
{
    if (s_con.usb_console) {
        s_con.usb_console(enable);
    }
}
