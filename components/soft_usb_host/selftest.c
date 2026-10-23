// Self-tests without a logic analyzer.
// RMT RX (80 MHz, 12.5 ns) listens to the same pins through the GPIO matrix while SPI drives them
// and records level durations - our built-in "oscilloscope" for ~48 edges.
// Run every test except "st codec" with NO device attached.
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/rmt_rx.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "usb_line.h"
#include "usb_phy.h"
#include "usb_host.h"
#include "uh_console.h"

extern uint32_t g_dec_cycles[3];

#define RMT_SYMS 64

static rmt_symbol_word_t s_syms[RMT_SYMS];
static QueueHandle_t s_rxq;

static bool on_rx_done(rmt_channel_handle_t ch, const rmt_rx_done_event_data_t *ev, void *ctx)
{
    BaseType_t hp = pdFALSE;
    size_t n = ev->num_symbols;
    xQueueSendFromISR(s_rxq, &n, &hp);
    return hp == pdTRUE;
}

static rmt_channel_handle_t rmt_open(int gpio)
{
    if (!s_rxq) {
        s_rxq = xQueueCreate(2, sizeof(size_t));
    }
    rmt_channel_handle_t ch = NULL;
    rmt_rx_channel_config_t cfg = {
        .gpio_num = gpio,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 80 * 1000 * 1000,
        .mem_block_symbols = 48,
    };
    if (rmt_new_rx_channel(&cfg, &ch) != ESP_OK) {
        uh_printf("RMT: failed to create a channel\r\n");
        return NULL;
    }
    rmt_rx_event_callbacks_t cbs = { .on_recv_done = on_rx_done };
    rmt_rx_register_event_callbacks(ch, &cbs, NULL);
    rmt_enable(ch);
    return ch;
}

static void rmt_close(rmt_channel_handle_t ch)
{
    rmt_disable(ch);
    rmt_del_channel(ch);
    phy_float(); // the RMT driver may have touched the pin setup - restore SPI routing
}

static int rmt_arm(rmt_channel_handle_t ch)
{
    xQueueReset(s_rxq);
    rmt_receive_config_t rc = {
        .signal_range_min_ns = 20,
        .signal_range_max_ns = 20000,
    };
    return rmt_receive(ch, s_syms, sizeof(s_syms), &rc);
}

// Print in 80 MHz ticks: H - high level, L - low. Returns the number of symbols.
static int rmt_wait_print(const char *title)
{
    size_t n = 0;
    if (xQueueReceive(s_rxq, &n, pdMS_TO_TICKS(100)) != pdTRUE) {
        uh_printf("%s: RMT caught nothing (no edges?)\r\n", title);
        return 0;
    }
    uh_printf("%s: %d symbols (12.5 ns ticks):\r\n ", title, (int)n);
    int col = 0;
    for (size_t i = 0; i < n; i++) {
        uh_printf(" %c%u", s_syms[i].level0 ? 'H' : 'L', s_syms[i].duration0);
        if (s_syms[i].duration1) {
            uh_printf(" %c%u", s_syms[i].level1 ? 'H' : 'L', s_syms[i].duration1);
        }
        if (++col % 8 == 0) {
            uh_printf("\r\n ");
        }
    }
    uh_printf("\r\n");
    return n;
}

/* --- st idle: does SPI drive the lines when idle --- */
static void st_idle(void)
{
    phy_take_pins();
    phy_float();
    int dp, dm;
    // Pull "against" J: if the level does not change, something is holding the line.
    phy_set_pulls(-1, 1);
    vTaskDelay(2);
    phy_lines(&dp, &dm);
    uh_printf("pulls D+ down, D- up: D+=%d D-=%d\r\n", dp, dm);
    phy_set_pulls(1, -1);
    vTaskDelay(2);
    int dp2, dm2;
    phy_lines(&dp2, &dm2);
    uh_printf("pulls D+ up, D- down: D+=%d D-=%d\r\n", dp2, dm2);
    phy_set_pulls(-1, -1);
    uh_printf("D+ idle: %s; D- idle: %s\r\n",
               dp == 1 ? "SPI holds 1" : (dp2 == 1 ? "free" : "SPI holds 0"),
               dm == 0 ? "SPI holds 0" : (dm2 == 0 ? "free" : "SPI holds 1"));
}

/* --- st map: which bit of the SPI pair goes to which pin, and jitter --- */
static void st_map(void)
{
    phy_take_pins();
    phy_float();
    // Pattern: J ... K x10 bits, SE0 x5 bits, J x4, then KJKJ... x16, J
    usb_bits_t *b = malloc(sizeof(usb_bits_t));
    ub_init(b);
    ub_idle(b, 8);
    for (int i = 0; i < 10; i++) b->s[b->n++] = LS_K;
    for (int i = 0; i < 5; i++) b->s[b->n++] = LS_SE0;
    for (int i = 0; i < 4; i++) b->s[b->n++] = LS_J;
    for (int i = 0; i < 16; i++) b->s[b->n++] = (i & 1) ? LS_J : LS_K;
    for (int i = 0; i < 4; i++) b->s[b->n++] = LS_J;
    int clk = 512;
    int pins[2] = { PHY_DP_GPIO, PHY_DM_GPIO };
    const char *nm[2] = { "D+ (GPIO19)", "D- (GPIO18)" };
    for (int p = 0; p < 2; p++) {
        ub_render(b, phy_txbuf(), clk);
        rmt_channel_handle_t ch = rmt_open(pins[p]);
        if (!ch) {
            break;
        }
        rmt_arm(ch);
        phy_xfer(clk, 0);
        uh_printf("phy raw=%08lx\r\n", (unsigned long)g_phy_last_raw);
        rmt_wait_print(nm[p]);
        rmt_close(ch);
    }
    free(b);
    uh_printf("expected with map=%d: D+ L~100 (K+SE0=15 bits), H~27, then 16 half-bits of 6-7;\r\n"
               "                      D- H~67 (K=10 bits), L~60, then ~6-7.\r\n"
               "if the D+ and D- pictures are swapped - 'set map %d'\r\n",
               g_line_map, !g_line_map);
}

/* --- st gap: length of the pause between SCT segments (DOUT+DIN -> CONF -> DOUT) --- */
static void st_gap(int conf_bitlen, bool pullup)
{
    phy_take_pins();
    phy_float();
    if (pullup) {
        // As if a device were attached (D+ pull-up): shows whether SPI releases the line in DIN and in the CONF pause.
        phy_set_pulls(1, -1);
    }
    static uint8_t seg2[64] __attribute__((aligned(4)));
    // Segment 1: DOUT ends with SE0 (D+ = 0), then DIN (lines released, D+ pulled down).
    usb_bits_t *b = malloc(sizeof(usb_bits_t));
    ub_init(b);
    for (int i = 0; i < 4; i++) b->s[b->n++] = LS_J;
    for (int i = 0; i < 6; i++) b->s[b->n++] = LS_SE0;
    int clk1 = 256;
    ub_render(b, phy_txbuf(), clk1);
    int last_edge = clk1 - USB_BITS_TO_CLK(6); // tick where D+ dropped into SE0
    // Segment 2: J right away (D+ rises) - this is the edge we catch.
    ub_init(b);
    for (int i = 0; i < 6; i++) b->s[b->n++] = LS_J;
    for (int i = 0; i < 3; i++) b->s[b->n++] = LS_SE0;
    int clk2 = 64;
    ub_render_at(b, seg2, clk2, 0);
    free(b);

    phy_seg_t segs[2] = {
        { .tx = phy_txbuf(), .tx_clk = clk1, .rx = phy_rxbuf(), .rx_clk = clk1 },
        { .tx = seg2, .tx_clk = clk2 },
    };
    rmt_channel_handle_t ch = rmt_open(PHY_DP_GPIO);
    if (!ch) {
        return;
    }
    int mn = 1 << 30, mx = 0;
    for (int it = 0; it < 8; it++) {
        rmt_arm(ch);
        if (phy_xfer_sct(segs, 2, conf_bitlen) != 0) {
            uh_printf("SCT failed\r\n");
            break;
        }
        if (pullup) {
            rmt_wait_print("D+ (pulled up, like a device)");
            rmt_close(ch);
            // Same transaction, listening on D-: in J it must stay low the whole time.
            ch = rmt_open(PHY_DM_GPIO);
            rmt_arm(ch);
            phy_xfer_sct(segs, 2, conf_bitlen);
            rmt_wait_print("D- (pulled down)");
            break;
        }
        size_t n = 0;
        if (xQueueReceive(s_rxq, &n, pdMS_TO_TICKS(100)) != pdTRUE) {
            uh_printf("RMT caught nothing\r\n");
            break;
        }
        // Look for the low stretch that starts at last_edge of segment 1 and ends with the edge of segment 2.
        int low = -1;
        for (size_t i = 0; i < n; i++) {
            uint32_t d[2] = { s_syms[i].duration0, s_syms[i].duration1 };
            int l[2] = { s_syms[i].level0, s_syms[i].level1 };
            for (int k = 0; k < 2; k++) {
                if (!l[k] && d[k] > (uint32_t)clk1) {
                    low = d[k];
                }
            }
        }
        if (low < 0) {
            uh_printf("iteration %d: long low stretch not found\r\n", it);
            rmt_wait_print("raw");
            continue;
        }
        // low = (clk1 - last_edge) [DOUT tail in SE0] + clk1 [DIN] + gap
        int gap = low - (clk1 - last_edge) - clk1;
        if (gap < mn) mn = gap;
        if (gap > mx) mx = gap;
    }
    rmt_close(ch);
    if (pullup) {
        phy_set_pulls(-1, -1);
        uh_printf("expected D+: H~212 (J) L~40+ (SE0 and rise), H (DIN + CONF), H~40 (J seg.2) L~20 (SE0);\r\n"
                   "  a short L4 before J is PREP pulling D+ down (SE0 spike). D-: L all the time, any H is noise.\r\n");
        return;
    }
    uh_printf("conf_bitlen=%d: pause between segments %d..%d ticks (%d..%d ns), ACK budget ~16 bits = 107 ticks\r\n",
               conf_bitlen, mn, mx, mn * 25 / 2, mx * 25 / 2);
}

/* --- st din: what SPI itself sees in the DIN phase with different pulls --- */
static void st_din(void)
{
    phy_take_pins();
    phy_float();
    // DOUT ends with SE0, then DIN: if the lines are released, the pulls should flip them.
    usb_bits_t *b = malloc(sizeof(usb_bits_t));
    ub_init(b);
    ub_idle(b, 4);
    for (int i = 0; i < 4; i++) b->s[b->n++] = LS_SE0;
    int clk = 1024;
    const struct { int dp, dm; const char *nm; } v[] = {
        { 1, -1, "D+ up, D- down (as with an FS device)" },
        { -1, 1, "D+ down, D- up" },
        { -1, -1, "both down (host without a device)" },
    };
    for (int i = 0; i < 3; i++) {
        phy_set_pulls(v[i].dp, v[i].dm);
        ub_render(b, phy_txbuf(), clk);
        phy_xfer(clk, clk);
        uh_printf("%s: DIN =", v[i].nm);
        ub_dump_runs(phy_rxbuf(), clk, 0, 12);
        int dp, dm;
        phy_lines(&dp, &dm);
        uh_printf("  after the transaction D+=%d D-=%d\r\n", dp, dm);
    }
    phy_set_pulls(-1, -1);
    free(b);
}

/* --- st codec: encoder -> decoder in memory --- */
static void st_codec(void)
{
    static uint8_t buf[1536] __attribute__((aligned(4))); // 64-byte packet with worst-case stuffing - ~1150
    usb_bits_t *b = malloc(sizeof(usb_bits_t));
    usb_rx_pkt_t *p = malloc(sizeof(usb_rx_pkt_t));
    uint8_t d[64], pk[80];
    int fails = 0;
    for (int len = 0; len <= 64; len += 7) {
        for (int i = 0; i < len; i++) {
            d[i] = (len & 1) ? 0xFF : (uint8_t)(i * 37 + len); // 0xFF - worst case for stuffing
        }
        int n = usb_mk_data(pk, (len & 1) ? PID_DATA1 : PID_DATA0, d, len);
        ub_init(b);
        ub_packet(b, pk, n);
        int clk = 6000;
        ub_render(b, buf, clk);
        // The decoder searches from tick 0 - the packet is placed mid-buffer: start = clk - length.
        int64_t td = esp_timer_get_time();
        ub_decode(buf, clk, 0, p);
        td = esp_timer_get_time() - td;
        int64_t tp0 = esp_timer_get_time();
        ub_peek_t pkk;
        ub_peek(buf, clk, &pkk);
        int64_t tpk = esp_timer_get_time() - tp0;
        static usb_rx_pkt_t p2;
        int64_t tsp = 1 << 30;
        for (int rep = 0; rep < 20; rep++) { // minimum of 20: without preemption by other tasks
            int64_t ts0 = esp_timer_get_time();
            ub_decode_span(buf, &pkk, &p2);
            int64_t dt = esp_timer_get_time() - ts0;
            if (dt < tsp) {
                tsp = dt;
            }
        }
        for (int rep = 0; rep < 20; rep++) {
            int64_t ts0 = esp_timer_get_time();
            ub_decode(buf, clk, 0, p);
            int64_t dt = esp_timer_get_time() - ts0;
            if (dt < td) {
                td = dt;
            }
        }
        if (p2.status != 0 || p2.len != len || memcmp(p2.data, d, len) != 0) {
            fails++;
            uh_printf("  len=%d: fast decoder failed: %s\r\n", len, p2.err ? p2.err : "data");
        }
        uh_printf("  len=%2d: decode %lld us, quick parse %lld, by bounds %lld us (edges %lu cycles, bytes %lu, bits %lu)\r\n", len, td, tpk, tsp, (unsigned long)g_dec_cycles[0], (unsigned long)g_dec_cycles[1], (unsigned long)g_dec_cycles[2]);
        bool ok = p->status == 0 && p->len == len && memcmp(p->data, d, len) == 0;
        if (!ok) {
            fails++;
            uh_printf("  len=%d: %s pid=%x got=%d\r\n", len, p->err ? p->err : "data", p->pid, p->len);
        }
    }
    uint8_t t[3];
    usb_mk_token(t, PID_SETUP, 0, 0);
    uh_printf("SETUP a0 e0 = %02x %02x %02x (expected 2d 00 10)\r\n", t[0], t[1], t[2]);
    uh_printf("codec: %s\r\n", fails ? "ERRORS" : "ok");
    free(b);
    free(p);
}

/* --- st sct: which segmented transaction variants work at all --- */
static void st_sct(void)
{
    phy_take_pins();
    static uint8_t b2[64] __attribute__((aligned(4)));
    memset(phy_txbuf(), ub_fill_byte(LS_J), 256);
    memset(b2, ub_fill_byte(LS_J), sizeof(b2));
    struct {
        const char *name;
        phy_seg_t s[2];
        int n;
    } v[] = {
        { "1 segment TX", { { phy_txbuf(), 64, NULL, 0 } }, 1 },
        { "1 segment TX+RX", { { phy_txbuf(), 64, phy_rxbuf(), 64 } }, 1 },
        { "1 segment RX", { { NULL, 0, phy_rxbuf(), 64 } }, 1 },
        { "2 segments TX, TX", { { phy_txbuf(), 64, NULL, 0 }, { b2, 64, NULL, 0 } }, 2 },
        { "2 segments TX+RX, TX", { { phy_txbuf(), 64, phy_rxbuf(), 64 }, { b2, 64, NULL, 0 } }, 2 },
    };
    for (int i = 0; i < (int)(sizeof(v) / sizeof(v[0])); i++) {
        for (int rst = 0; rst < 2; rst++) {
            if (rst) {
                phy_hard_reset();
            }
            int r = phy_xfer_sct(v[i].s, v[i].n, 16);
            uh_printf("  %-22s %s: %s raw=%08lx\r\n", v[i].name, rst ? "after reset" : "           ",
                       r ? "ERROR" : "ok", (unsigned long)g_phy_last_raw);
        }
    }
    phy_hard_reset();
}

static void cmd_st(int argc, char **argv)
{
    if (argc < 2) {
        uh_printf("st idle|map|gap [conf_bitlen]|codec\r\n");
        return;
    }
    uh_lock();
    if (!strcmp(argv[1], "idle")) {
        st_idle();
    } else if (!strcmp(argv[1], "map")) {
        st_map();
    } else if (!strcmp(argv[1], "gap")) {
        st_gap(argc > 2 ? atoi(argv[2]) : g_sct_gap, false);
    } else if (!strcmp(argv[1], "din")) {
        st_din();
    } else if (!strcmp(argv[1], "float")) {
        st_gap(g_sct_gap, true);
    } else if (!strcmp(argv[1], "sct")) {
        st_sct();
    } else if (!strcmp(argv[1], "codec")) {
        st_codec();
    } else {
        uh_printf("no such test\r\n");
    }
    uh_unlock();
}

void selftest_init(void)
{
    uh_cmd_register("st", "self-tests: st idle|map|gap [n]|codec (no device attached!)", cmd_st);
}
