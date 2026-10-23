#include "netlog.h"

#include <stdio.h>
#include <string.h>
#include <errno.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/stream_buffer.h"
#include "lwip/sockets.h"
#include "esp_log.h"
#include "esp_attr.h"

#define CON_PORT 23
#define MAX_CMDS 48

static const char *TAG = "netlog";

static volatile int s_client = -1;
static vprintf_like_t s_orig_vprintf;

static struct {
    const char *name;
    const char *help;
    cmd_fn_t fn;
} s_cmds[MAX_CMDS];
static int s_ncmds;

static TaskHandle_t s_con_task;
static StreamBufferHandle_t s_async;
static volatile bool s_stdout = true;
static uint32_t s_dropped;

static void sock_write(const char *buf, int len)
{
    int c = s_client;
    if (c < 0) {
        return;
    }
    int off = 0;
    while (off < len) {
        int n = send(c, buf + off, len - off, 0);
        if (n <= 0) {
            break;
        }
        off += n;
    }
}

// The console task writes to the socket directly (it may wait for the network). Everyone else writes only to
// a ring buffer without waiting: otherwise printing while holding the USB bus lock delays SOF by milliseconds
// and the device falls asleep (suspend after 3 ms of silence).
// "Black box": the tail of all output in RTC memory, survives a software reboot and the watchdog.
// After a restart the "log" command shows what happened before the hang.
#define BB_SIZE 2048
#define BB_MAGIC 0xB1ACB0C5
static RTC_NOINIT_ATTR struct {
    uint32_t magic;
    uint32_t pos;
    char buf[BB_SIZE];
} s_bb;
static char s_bb_prev[BB_SIZE + 1]; // copy from the previous boot
static int s_bb_prev_len;

static void con_write(const char *buf, int len)
{
    for (int i = 0; i < len; i++) {
        s_bb.buf[s_bb.pos++ % BB_SIZE] = buf[i];
    }
    if (s_stdout) {
        fwrite(buf, 1, len, stdout);
    }
    if (xTaskGetCurrentTaskHandle() == s_con_task || !s_async) {
        sock_write(buf, len);
    } else if (xStreamBufferSend(s_async, buf, len, 0) != (size_t)len) {
        s_dropped++;
    }
}

static void writer_task(void *arg)
{
    static char buf[512];
    for (;;) {
        size_t n = xStreamBufferReceive(s_async, buf, sizeof(buf), portMAX_DELAY);
        if (n) {
            sock_write(buf, n);
        }
    }
}

void netlog_stdout(bool enable)
{
    s_stdout = enable;
}

static int netlog_vprintf(const char *fmt, va_list ap)
{
    char buf[256];
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    if (n < 0) {
        return n;
    }
    if (n >= (int)sizeof(buf)) {
        n = sizeof(buf) - 1;
    }
    con_write(buf, n);
    return n;
}

void con_printf(const char *fmt, ...)
{
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n < 0) {
        return;
    }
    if (n >= (int)sizeof(buf)) {
        n = sizeof(buf) - 1;
    }
    con_write(buf, n);
}

void con_hexdump(const void *data, int len)
{
    const uint8_t *p = data;
    for (int i = 0; i < len; i += 16) {
        char line[80];
        int o = snprintf(line, sizeof(line), "  %04x:", i);
        for (int j = i; j < i + 16 && j < len; j++) {
            o += snprintf(line + o, sizeof(line) - o, " %02x", p[j]);
        }
        snprintf(line + o, sizeof(line) - o, "\r\n");
        con_write(line, strlen(line));
    }
}

void cmd_register(const char *name, const char *help, cmd_fn_t fn)
{
    if (s_ncmds < MAX_CMDS) {
        s_cmds[s_ncmds].name = name;
        s_cmds[s_ncmds].help = help;
        s_cmds[s_ncmds].fn = fn;
        s_ncmds++;
    }
}

static void cmd_help(int argc, char **argv)
{
    for (int i = 0; i < s_ncmds; i++) {
        con_printf("  %-10s %s\r\n", s_cmds[i].name, s_cmds[i].help);
    }
}

static void dispatch(char *line)
{
    char *argv[12];
    int argc = 0;
    char *save = NULL;
    for (char *t = strtok_r(line, " \t\r\n", &save); t && argc < 12; t = strtok_r(NULL, " \t\r\n", &save)) {
        argv[argc++] = t;
    }
    if (argc == 0) {
        return;
    }
    for (int i = 0; i < s_ncmds; i++) {
        if (strcmp(argv[0], s_cmds[i].name) == 0) {
            s_cmds[i].fn(argc, argv);
            return;
        }
    }
    con_printf("unknown command: %s (help)\r\n", argv[0]);
}

static void console_task(void *arg)
{
    int ls = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    int one = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(CON_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    bind(ls, (struct sockaddr *)&addr, sizeof(addr));
    listen(ls, 1);
    ESP_LOGI(TAG, "console on tcp/%d", CON_PORT);

    char line[256];
    for (;;) {
        int c = accept(ls, NULL, NULL);
        if (c < 0) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        struct timeval tv = { .tv_sec = 2 };
        setsockopt(c, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
        s_client = c;
        con_printf("usbip_bridge console, help - list of commands\r\n> ");
        int len = 0;
        for (;;) {
            char ch;
            int n = recv(c, &ch, 1, 0);
            if (n <= 0) {
                break;
            }
            if (ch == '\n' || ch == '\r') {
                if (len > 0) {
                    line[len] = 0;
                    dispatch(line);
                    len = 0;
                    con_printf("> ");
                }
            } else if (len < (int)sizeof(line) - 1) {
                line[len++] = ch;
            }
        }
        s_client = -1;
        close(c);
    }
}

static void cmd_log(int argc, char **argv)
{
    con_printf("--- log tail from the previous boot (%d bytes) ---\r\n", s_bb_prev_len);
    for (int i = 0; i < s_bb_prev_len; i += 256) {
        int n = s_bb_prev_len - i < 256 ? s_bb_prev_len - i : 256;
        con_write(s_bb_prev + i, n);
    }
    con_printf("\r\n--- end ---\r\n");
}

void netlog_start(void)
{
    // Save the previous boot's "black box" before new output overwrites it.
    if (s_bb.magic == BB_MAGIC) {
        uint32_t n = s_bb.pos < BB_SIZE ? s_bb.pos : BB_SIZE;
        uint32_t start = s_bb.pos - n;
        for (uint32_t i = 0; i < n; i++) {
            s_bb_prev[i] = s_bb.buf[(start + i) % BB_SIZE];
        }
        s_bb_prev_len = n;
    }
    s_bb.magic = BB_MAGIC;
    s_bb.pos = 0;
    cmd_register("log", "log tail from the previous boot (what happened before the reset)", cmd_log);
    cmd_register("help", "list of commands", cmd_help);
    s_orig_vprintf = esp_log_set_vprintf(netlog_vprintf);
    s_async = xStreamBufferCreate(4096, 1);
    xTaskCreate(writer_task, "conwr", 3072, NULL, 3, NULL);
    xTaskCreate(console_task, "console", 8192, NULL, 5, &s_con_task);
}
