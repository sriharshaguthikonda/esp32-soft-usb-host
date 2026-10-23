#include "trace.h"

#include <string.h>
#include <stdlib.h>
#include "esp_timer.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "uh_console.h"

#define TR_N 256 // RAM is scarce: the heap ran out while printing

typedef struct {
    uint32_t t;
    uint8_t code;
    uint16_t arg;
} tr_t;

static tr_t s_tr[TR_N];
static volatile int s_n;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
volatile bool g_trace_on;

void IRAM_ATTR trace_ev_slow(uint8_t code, uint16_t arg)
{
    uint32_t t = (uint32_t)esp_timer_get_time();
    portENTER_CRITICAL_SAFE(&s_mux);
    int i = s_n;
    if (i < TR_N) {
        s_tr[i].t = t;
        s_tr[i].code = code;
        s_tr[i].arg = arg;
        s_n = i + 1;
    } else {
        g_trace_on = false;
    }
    portEXIT_CRITICAL_SAFE(&s_mux);
}

static const char *s_names[] = {
    [TR_PASS] = "pass", [TR_STEP_B] = "step>", [TR_STEP_E] = "step<", [TR_LOCKED] = "bus+",
    [TR_UNLOCK] = "bus-", [TR_RESUMED] = "CPU back", [TR_IN_P1] = "IN p1", [TR_IN_ACK] = "IN ACK",
    [TR_IN_DEC] = "IN decode", [TR_OUT] = "OUT", [TR_SOF] = "SOF", [TR_YIELD] = "yield",
    [TR_DELAY] = "delay", [TR_WAKE] = "woke", [TR_SUBMIT] = "SUBMIT", [TR_RET] = "RET>",
    [TR_RET_DONE] = "RET<",
};

static void cmd_trace(int argc, char **argv)
{
    if (argc > 1 && !strcmp(argv[1], "on")) {
        s_n = 0;
        // delayed start, to have time to begin a transfer (trace on <ms>)
        int delay_ms = argc > 2 ? atoi(argv[2]) : 0;
        if (delay_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(delay_ms));
        }
        g_trace_on = true;
        uh_printf("recording trace (%d events)\r\n", TR_N);
        return;
    }
    if (argc > 1 && !strcmp(argv[1], "dump")) {
        g_trace_on = false;
        int from = argc > 2 ? atoi(argv[2]) : 0;
        int cnt = argc > 3 ? atoi(argv[3]) : s_n;
        uint32_t t0 = s_n ? s_tr[0].t : 0, prev = 0;
        for (int i = from; i < s_n && i < from + cnt; i++) {
            uint32_t t = s_tr[i].t - t0;
            const char *nm = s_tr[i].code < sizeof(s_names) / sizeof(s_names[0]) && s_names[s_tr[i].code] ?
                             s_names[s_tr[i].code] : "?";
            uh_printf("%7lu %+6ld %-10s %u\r\n", (unsigned long)t, (long)(t - prev), nm, s_tr[i].arg);
            prev = t;
            if (i % 50 == 49) {
                vTaskDelay(pdMS_TO_TICKS(20)); // let the console drain
            }
        }
        return;
    }
    uh_printf("trace on [delay ms] | trace dump [from] [count]; recorded %d\r\n", s_n);
}

void trace_init(void)
{
    uh_cmd_register("trace", "time trace: trace on [ms] | dump [from] [count]", cmd_trace);
}
