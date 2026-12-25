#include "usb_host.h"

#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_attr.h"
#include "usb_line.h"
#include "usb_phy.h"
#include "uh_console.h"
#include "trace.h"



uh_device_t g_dev;
int g_verbose = 1;
int g_ack_margin = 4;
int g_sct_gap = 0;

static SemaphoreHandle_t s_bus;
static volatile bool s_running;   // bus active - send SOFs
static int64_t s_last_sof;
static int64_t s_max_sof_gap;     // longest interval between SOFs, us
static uint32_t s_sof_gaps_3ms;   // how many times the device could have gone into suspend
static int64_t s_max_wake_gap;    // longest interval between SOF task wake-ups
static int64_t s_max_mutex_wait;  // longest bus mutex wait by the SOF task
static uint16_t s_frame;

static usb_bits_t s_bits, s_bits2; // s_bits2 - for preparing an OUT packet while the previous one is on the wire
static usb_rx_pkt_t s_pkt;
static uint8_t s_ackbuf[64] __attribute__((aligned(4)));
static uint8_t s_pk[1100];

static uint32_t s_stat_xact, s_stat_err, s_stat_nak, s_stat_sof;
static uint32_t s_stat_shift; // IN: the retry was shifted but the data is intact (accepted by CRC)
// Transaction time (us): total and the part spent waiting for the hardware (phy_xfer*). Index: 0 - OUT/SETUP, 1 - IN.
static int64_t s_t_total[2], s_t_hw[2];
static uint32_t s_t_n[2];
// IN maxima by part: 0 - whole pass 1, 1 - pass 2 preparation, 2 - SCT, 3 - pass 2 decoding.
static int64_t s_in_max[4];
static int64_t s_in_sum[4];
static uint32_t s_in_cnt[4];
// xact_txrx by part (all directions): preparation, hardware, decoding
static int64_t s_x_render, s_x_hw, s_x_decode;
static uint32_t s_x_n;
#define IN_MAX(i, v) do { int64_t _v = (v); if (_v > s_in_max[i]) s_in_max[i] = _v; s_in_sum[i] += _v; s_in_cnt[i]++; } while (0)

static inline int64_t hw_xfer(int tx, int rx, int64_t *acc)
{
    int64_t t = esp_timer_get_time();
    int r = phy_xfer(tx, rx);
    *acc += esp_timer_get_time() - t;
    return r;
}

#define R4(x) (((x) + 3) & ~3)
#define HS_RX_BITS 48

const char *uh_err(int code)
{
    switch (code) {
    case UH_OK: return "ok";
    case UH_NAK: return "NAK";
    case UH_STALL: return "STALL";
    case UH_EIO: return "EIO";
    case UH_TIMEOUT: return "timeout";
    case UH_EPROTO: return "protocol";
    case UH_NODEV: return "no device";
    case UH_LOST: return "packet acknowledged but corrupted";
    default: return "?";
    }
}

// Who holds the bus and for how long: the SOF task sometimes waits > 2 ms for the mutex, find the culprit.
static int64_t s_lock_t, s_max_hold;
static void *s_lock_caller, *s_max_hold_caller;

static UBaseType_t s_lock_prio;

// While owning the bus the task is raised to the maximum priority: otherwise Wi-Fi and lwIP
// (priorities 18-23) preempt the worker task in the middle of a transaction, the bus stays busy for milliseconds
// and SOFs stop. A transaction is short (hundreds of us), the network barely notices.
void __attribute__((noinline)) uh_lock(void)
{
    UBaseType_t prio = uxTaskPriorityGet(NULL);
    vTaskPrioritySet(NULL, configMAX_PRIORITIES - 1);
    xSemaphoreTake(s_bus, portMAX_DELAY);
    trace_ev(TR_LOCKED, 0);
    s_lock_prio = prio;
    s_lock_t = esp_timer_get_time();
    s_lock_caller = __builtin_return_address(0);
}

void uh_unlock(void)
{
    int64_t hold = esp_timer_get_time() - s_lock_t;
    if (hold > s_max_hold) {
        s_max_hold = hold;
        s_max_hold_caller = s_lock_caller;
    }
    UBaseType_t prio = s_lock_prio;
    trace_ev(TR_UNLOCK, 0);
    xSemaphoreGive(s_bus);
    vTaskPrioritySet(NULL, prio);
    trace_ev(TR_RESUMED, 0);
}

static void dump_rx(const char *what, int clk)
{
    uh_printf("  %s: %s (sop=%d eop=%d end=%d)\r\n", what, s_pkt.err ? s_pkt.err : "ok",
               s_pkt.sop_clk, s_pkt.eop_clk, s_pkt.end_clk);
    ub_dump_runs(phy_rxbuf(), clk, 0, 60);
}

static void send_sof(void)
{
    uint8_t t[3];
    usb_mk_sof(t, s_frame);
    s_frame = (s_frame + 1) & 0x7FF;
    ub_init(&s_bits);
    ub_packet(&s_bits, t, 3);
    int clk = R4(USB_TX_CLK(s_bits.n));
    ub_render(&s_bits, phy_txbuf(), clk);
    phy_xfer(clk, 0);
    int64_t now = esp_timer_get_time();
    // A > 3 ms pause in bus activity - per the spec the device goes into suspend.
    if (s_last_sof) {
        int64_t gap = now - s_last_sof;
        if (gap > s_max_sof_gap) {
            s_max_sof_gap = gap;
        }
        if (gap > 3000) {
            s_sof_gaps_3ms++;
        }
    }
    s_last_sof = now;
    s_stat_sof++;
    trace_ev(TR_SOF, 0);
}

static inline void sof_if_due(void)
{
    if (s_running && esp_timer_get_time() - s_last_sof >= 950) {
        send_sof();
    }
}

static void sof_task(void *arg)
{
    int64_t prev_wake = 0;
    for (;;) {
        vTaskDelay(1);
        int64_t wake = esp_timer_get_time();
        if (prev_wake && wake - prev_wake > s_max_wake_gap) {
            s_max_wake_gap = wake - prev_wake;
        }
        prev_wake = wake;
        // Wait for the mutex instead of trying without waiting: then the holder (the USB/IP worker task) inherits
        // our priority and cannot be preempted by Wi-Fi in the middle of a transaction. Otherwise SOFs disappear for
        // 3-5 ms and the device goes into suspend.
        if (s_running && xSemaphoreTake(s_bus, pdMS_TO_TICKS(2)) == pdTRUE) {
            int64_t got = esp_timer_get_time() - wake;
            if (got > s_max_mutex_wait) {
                s_max_mutex_wait = got;
            }
            sof_if_due();
            xSemaphoreGive(s_bus);
        }
    }
}

// Send the packets from s_bits and receive a response of up to rx_bits bits. The result is in s_pkt.
static int64_t *s_hw_acc = &s_t_hw[0];

static int IRAM_ATTR xact_txrx(int rx_bits)
{
    int txc = USB_TX_CLK(s_bits.n);
    int rxc = USB_BITS_TO_CLK(rx_bits);
    int clk = R4(txc > rxc ? txc : rxc);
    int64_t a = esp_timer_get_time();
    ub_render(&s_bits, phy_txbuf(), clk);
    int64_t b = esp_timer_get_time();
    s_x_render += b - a;
    s_stat_xact++;
    if (hw_xfer(clk, clk, s_hw_acc) != 0) {
        return UH_EIO;
    }
    int64_t c = esp_timer_get_time();
    s_x_hw += c - b;
    ub_decode(phy_rxbuf(), clk, 0, &s_pkt);
    s_x_decode += esp_timer_get_time() - c;
    s_x_n++;
    if (s_pkt.status != 0) {
        s_stat_err++;
        if (g_verbose) {
            dump_rx("response", clk);
        }
        return UH_EIO;
    }
    return UH_OK;
}

static int handshake_result(void)
{
    switch (s_pkt.pid) {
    case PID_ACK: return UH_OK;
    case PID_NAK: s_stat_nak++; return UH_NAK;
    case PID_STALL: return UH_STALL;
    default: return UH_EPROTO;
    }
}

static int IRAM_ATTR out_like(uint8_t tok, uint8_t addr, uint8_t ep, uint8_t dpid, const uint8_t *data, int len)
{
    sof_if_due();
    int64_t t0 = esp_timer_get_time();
    s_hw_acc = &s_t_hw[0];
    uint8_t t[3];
    usb_mk_token(t, tok, addr, ep);
    ub_init(&s_bits);
    ub_packet(&s_bits, t, 3);
    ub_idle(&s_bits, 4);
    int n = usb_mk_data(s_pk, dpid, data, len);
    ub_packet(&s_bits, s_pk, n);
    int r = xact_txrx(HS_RX_BITS);
    trace_ev(TR_OUT, r == UH_OK ? s_pkt.pid : 0xFF);
    s_t_total[0] += esp_timer_get_time() - t0;
    s_t_n[0]++;
    if (r != UH_OK) {
        return r;
    }
    r = handshake_result();
    if (g_verbose > 2 || (g_verbose > 1 && s_pkt.pid != PID_NAK)) {
        uh_printf("  %s a%d e%d %s[%d] -> %s\r\n", usb_pid_name(tok), addr, ep, usb_pid_name(dpid), len,
                   usb_pid_name(s_pkt.pid));
    }
    return r;
}

int uh_setup(uint8_t addr, const uint8_t setup[8])
{
    return out_like(PID_SETUP, addr, 0, PID_DATA0, setup, 8);
}

int uh_out(uint8_t addr, uint8_t ep, int toggle, const uint8_t *data, int len)
{
    return out_like(PID_OUT, addr, ep, toggle ? PID_DATA1 : PID_DATA0, data, len);
}

// The ACK is always the same: it is rendered once (again only if the line mapping changes).
static int s_ack_clk, s_ack_key = -1;

static int IRAM_ATTR ack_render(void)
{
    int key = g_dp_inv | (g_line_map << 1);
    if (key != s_ack_key) {
        ub_init(&s_bits2);
        uint8_t ack = usb_pid_byte(PID_ACK);
        ub_packet(&s_bits2, &ack, 1);
        s_ack_clk = R4(USB_TX_CLK(s_bits2.n) + 2);
        ub_render_at(&s_bits2, s_ackbuf, s_ack_clk, 0);
        s_ack_key = key;
    }
    return s_ack_clk;
}

// Prepared OUT packets (token + DATA, already as SPI samples). Two slots: while one is on the wire,
// the next one is rendered into the other. After a NAK the packet is resent from its slot without re-rendering.
#define OUT_SLOT_BYTES 1536 // a 64-byte packet with worst-case bit stuffing is ~1150 bytes
typedef struct {
    uint8_t buf[OUT_SLOT_BYTES] __attribute__((aligned(4)));
    bool valid;
    uint32_t key;      // who requested it (URB seqnum) - so a new URB at the same address is not mistaken for it
    const uint8_t *data;
    int len, toggle, clk, key2;
    uint8_t addr, ep;
} out_slot_t;
static out_slot_t s_slot[2];
int g_in_overlap = 1;     // IN: decode pass 1 while pass 2 is on the bus
int g_burst_us = 800;     // how long to hold the bus for one endpoint at a time (0 - one packet)
// USB/IP server parameters: defined here because the host's "set" command changes them.
int g_wb = 1;                 // bulk OUT: early completion (write-behind)
int g_nak_backoff_max = 1000; // max pause after NAK, us
int g_ret_batch_ms = 10;      // delay before sending a batch of replies, ms
uint32_t g_burst_pkts, g_burst_n, g_out_reuse; // burst statistics and resends without re-rendering
// Where the time of an OUT packet in a burst goes (us): rendering the current one, DMA start, rendering the next,
// waiting for the bus, parsing the handshake. Plus the device response delay (clocks after our transmission ends).
static int64_t s_ob_prep, s_ob_start, s_ob_next, s_ob_wait, s_ob_dec;
static uint32_t s_ob_n, s_ob_slow_dec;
static int s_hs_sop_min = 1 << 30, s_hs_sop_max;
static int64_t s_hs_sop_sum;
static uint32_t s_hs_sop_n;

void uh_out_invalidate(void)
{
    s_slot[0].valid = s_slot[1].valid = false;
}

static bool IRAM_ATTR slot_match(const out_slot_t *sl, uint32_t key, uint8_t addr, uint8_t ep, const uint8_t *data,
                                 int len, int toggle)
{
    return sl->valid && sl->key == key && sl->addr == addr && sl->ep == ep && sl->data == data && sl->len == len &&
           sl->toggle == toggle && sl->key2 == (g_dp_inv | (g_line_map << 1));
}

int g_fast_out = 0; // fast OUT encoder: enabled at startup if it matches the regular encoder

static int IRAM_ATTR slot_prepare(out_slot_t *sl, uint32_t key, uint8_t addr, uint8_t ep, const uint8_t *data,
                                  int len, int toggle)
{
    if (g_fast_out && len <= 64) {
        sl->valid = false;
        int clk = ub_render_out(sl->buf, OUT_SLOT_BYTES, PID_OUT, addr, ep, toggle ? PID_DATA1 : PID_DATA0, data, len,
                                USB_BITS_TO_CLK(HS_RX_BITS));
        if (clk > 0) {
            sl->key = key;
            sl->key2 = g_dp_inv | (g_line_map << 1);
            sl->addr = addr;
            sl->ep = ep;
            sl->data = data;
            sl->len = len;
            sl->toggle = toggle;
            sl->clk = clk;
            sl->valid = true;
            return 0;
        }
    }
    uint8_t t[3];
    usb_mk_token(t, PID_OUT, addr, ep);
    ub_init(&s_bits2);
    ub_packet(&s_bits2, t, 3);
    ub_idle(&s_bits2, 4);
    int n = usb_mk_data(s_pk, toggle ? PID_DATA1 : PID_DATA0, data, len);
    ub_packet(&s_bits2, s_pk, n);
    int txc = USB_TX_CLK(s_bits2.n);
    int rxc = USB_BITS_TO_CLK(HS_RX_BITS);
    int clk = R4(txc > rxc ? txc : rxc);
    sl->valid = false;
    if (clk / 4 > OUT_SLOT_BYTES) {
        return -1;
    }
    ub_render(&s_bits2, sl->buf, clk);
    sl->key = key;
    sl->key2 = g_dp_inv | (g_line_map << 1);
    sl->addr = addr;
    sl->ep = ep;
    sl->data = data;
    sl->len = len;
    sl->toggle = toggle;
    sl->clk = clk;
    sl->valid = true;
    return 0;
}

// Burst of OUT packets for one endpoint under a single bus lock (call with uh_lock held).
// buf/len - the whole URB, *done/*zlp_sent - how much has been sent; *toggle flips on every ACK.
// Returns UH_OK - the whole URB was sent; UH_NAK - the device is not ready or the budget ran out
// (*progress tells whether anything was sent); otherwise an error.
int IRAM_ATTR uh_out_burst(uint32_t key, uint8_t addr, uint8_t ep, int mps, const uint8_t *buf, int len,
                           bool want_zlp, int *done, bool *zlp_sent, int *toggle, bool *progress)
{
    int64_t t_start = esp_timer_get_time();
    int npk = 0;
    int cur = 0;
    int r = UH_NAK;
    for (;;) {
        int off = *done;
        int c = len - off < mps ? len - off : mps;
        if (off >= len && (!want_zlp || *zlp_sent)) {
            r = UH_OK;
            break;
        }
        sof_if_due();
        int64_t t0 = esp_timer_get_time();
        // current packet: in one of the slots (prepared in advance) or render it now
        out_slot_t *sl = &s_slot[cur];
        int64_t tp0 = esp_timer_get_time();
        if (slot_match(sl, key, addr, ep, buf + off, c, *toggle)) {
            g_out_reuse++;
        } else if (slot_match(&s_slot[cur ^ 1], key, addr, ep, buf + off, c, *toggle)) {
            cur ^= 1;
            sl = &s_slot[cur];
            g_out_reuse++;
        } else if (slot_prepare(sl, key, addr, ep, buf + off, c, *toggle) != 0) {
            r = UH_EPROTO;
            break;
        }
        s_stat_xact++;
        int64_t tp1 = esp_timer_get_time();
        if (phy_start(sl->buf, sl->clk, phy_rxbuf(), sl->clk) != 0) {
            r = UH_EIO;
            break;
        }
        int64_t tp2 = esp_timer_get_time();
        // While the packet is on the wire, render the next one (assuming an ACK: the toggle will flip).
        int noff = off + c;
        bool nzlp = *zlp_sent || c == 0;
        if (!(noff >= len && (!want_zlp || nzlp))) {
            int nc = len - noff < mps ? len - noff : mps;
            out_slot_t *ns = &s_slot[cur ^ 1];
            if (!slot_match(ns, key, addr, ep, buf + noff, nc, *toggle ^ 1)) {
                slot_prepare(ns, key, addr, ep, buf + noff, nc, *toggle ^ 1);
            }
        }
        int64_t th = esp_timer_get_time();
        int hr = phy_wait();
        int64_t te = esp_timer_get_time();
        s_t_hw[0] += te - th;
        s_t_n[0]++;
        s_ob_prep += tp1 - tp0;
        s_ob_start += tp2 - tp1;
        s_ob_next += th - tp2;
        s_ob_wait += te - th;
        s_ob_n++;
        if (hr != 0) {
            s_t_total[0] += te - t0;
            r = UH_EIO;
            break;
        }
        // The handshake (ACK/NAK/STALL) is a single PID: fast parse, the full decoder only if that fails.
        ub_peek_t hp;
        if (ub_peek(phy_rxbuf(), sl->clk, &hp) == 0) {
            s_pkt.status = 0;
            s_pkt.pid = hp.pid;
            if (hp.sop < s_hs_sop_min) {
                s_hs_sop_min = hp.sop;
            }
            if (hp.sop > s_hs_sop_max) {
                s_hs_sop_max = hp.sop;
            }
            s_hs_sop_sum += hp.sop;
            s_hs_sop_n++;
        } else {
            s_ob_slow_dec++;
            ub_decode(phy_rxbuf(), sl->clk, 0, &s_pkt);
        }
        s_ob_dec += esp_timer_get_time() - te;
        s_t_total[0] += esp_timer_get_time() - t0;
        trace_ev(TR_OUT, s_pkt.status == 0 ? s_pkt.pid : 0xFF);
        if (s_pkt.status != 0) {
            s_stat_err++;
            if (g_verbose) {
                dump_rx("response", sl->clk);
            }
            r = UH_EIO;
            break;
        }
        r = handshake_result();
        if (r != UH_OK) {
            break; // NAK: the slot is kept, the resend goes without re-rendering
        }
        sl->valid = false;
        *toggle ^= 1;
        *done = noff;
        if (c == 0) {
            *zlp_sent = true;
        }
        *progress = true;
        npk++;
        cur ^= 1;
        r = UH_NAK;
        if (esp_timer_get_time() - t_start >= g_burst_us) {
            if (*done >= len && (!want_zlp || *zlp_sent)) {
                r = UH_OK;
            }
            break;
        }
    }
    if (npk) {
        g_burst_pkts += npk;
        g_burst_n++;
    }
    return r;
}

// Pass 2 of IN is received into a separate buffer: pass 1 data is decoded only after the ACK.
static uint8_t s_rx2[2048] __attribute__((aligned(4)));

int IRAM_ATTR uh_in(uint8_t addr, uint8_t ep, uint8_t *buf, int maxlen, int *len, uint8_t *pid)
{
    sof_if_due();
    int64_t t0 = esp_timer_get_time();
    s_t_n[1]++;
    uint8_t t[3];
    usb_mk_token(t, PID_IN, addr, ep);
    ub_init(&s_bits);
    ub_packet(&s_bits, t, 3);
    int txc = USB_TX_CLK(s_bits.n);

    // Pass 1: IN without ACK - learn what the device answers and where the packet ends. The device must
    // repeat the same data. Only a quick parse here (PID and boundaries): the sooner the ACK goes out, the
    // sooner the device starts preparing the next packet.
    // EP0 discovery can see a larger response before its maximum packet size is known.
    // Capture a full-size packet at address zero; retain maxlen for the actual copy/check.
    int capture_len = (addr == 0 && ep == 0) ? 64 : maxlen;
    int rx_bits = 24 + 16 + ((capture_len + 2) * 8 * 7 + 5) / 6 + 6;
    int rxc = USB_BITS_TO_CLK(rx_bits);
    int clk = R4(txc > rxc ? txc : rxc);
    ub_render(&s_bits, phy_txbuf(), clk);
    s_stat_xact++;
    if (hw_xfer(clk, clk, &s_t_hw[1]) != 0) {
        s_t_total[1] += esp_timer_get_time() - t0;
        return UH_EIO;
    }
    ub_peek_t pk;
    int pr = ub_peek(phy_rxbuf(), clk, &pk);
    trace_ev(TR_IN_P1, pr ? 0xFF : pk.pid);
    int64_t t1 = esp_timer_get_time();
    IN_MAX(0, t1 - t0);
    if (pr != 0) {
        s_stat_err++;
        if (g_verbose) {
            uh_printf("  IN pass 1: parse %d (%s), a%u e%u max=%d capture=%d clocks=%d\r\n",
                      pr, pr == -5 ? "no EOP in window" : pr == -4 ? "bad PID" :
                      pr == -3 ? "bad SYNC/PID" : pr == -2 ? "short header" : "no response",
                      (unsigned)addr, (unsigned)ep, maxlen, capture_len, clk);
            if (addr == 0 && ep == 0) {
                // Log the beginning and tail, including idle or a missed EOP.
                ub_dump_runs(phy_rxbuf(), clk, 0, 160);
                if (clk > 256) ub_dump_runs(phy_rxbuf(), clk, clk - 256, 256);
            } else {
                ub_dump_runs(phy_rxbuf(), clk, 0, 40);
            }
        }
        s_t_total[1] += t1 - t0;
        return UH_EIO;
    }
    if (pk.pid != PID_DATA0 && pk.pid != PID_DATA1) {
        s_t_total[1] += t1 - t0;
        s_pkt.pid = pk.pid;
        int r = handshake_result();
        if (g_verbose > 2) {
            uh_printf("  IN a%d e%d -> %s\r\n", addr, ep, usb_pid_name(pk.pid));
        }
        return r == UH_OK ? UH_EPROTO : r;
    }

    // Pass 2: the same IN, capture cut at the end of the packet, the next segment is the ACK.
    int clk1 = R4(txc > pk.end + g_ack_margin ? txc : pk.end + g_ack_margin);
    if (clk1 > (int)sizeof(s_rx2) * 4) {
        return UH_EPROTO;
    }
    ub_render(&s_bits, phy_txbuf(), clk1);
    int clk2 = ack_render();
    phy_seg_t segs[2] = {
        { .tx = phy_txbuf(), .tx_clk = clk1, .rx = s_rx2, .rx_clk = clk1 },
        { .tx = s_ackbuf, .tx_clk = clk2 },
    };
    s_stat_xact++;
    int64_t th = esp_timer_get_time();
    IN_MAX(1, th - t1);
    // While pass 2 (packet repeat + ACK) is running, decode the pass 1 data: the bus and the CPU
    // work in parallel, so decoding no longer makes the transaction longer.
    int sr = phy_sct_start(segs, 2, g_sct_gap);
    bool ok = false;
    if (sr == 0) {
        if (g_in_overlap) {
            ub_decode_span(phy_rxbuf(), &pk, &s_pkt);
            ok = s_pkt.status == 0 && s_pkt.pid == pk.pid;
        }
        sr = phy_wait();
        if (!g_in_overlap && sr == 0) {
            ub_decode_span(phy_rxbuf(), &pk, &s_pkt);
            ok = s_pkt.status == 0 && s_pkt.pid == pk.pid;
        }
    }
    trace_ev(TR_IN_ACK, 0);
    int64_t t2 = esp_timer_get_time();
    IN_MAX(2, t2 - th);
    s_t_hw[1] += t2 - th;
    if (sr != 0) {
        s_t_total[1] += t2 - t0;
        return UH_EIO;
    }

    // The device repeated the same packet (start and end in the same places) - so the ACK landed at
    // its end and the device received it.
    int sop2 = 0;
    while (sop2 < clk1 && ub_state(s_rx2, sop2) != LS_K) {
        sop2++;
    }
    int shift = sop2 - pk.sop, e = pk.eop + shift;
    bool same = shift >= -6 && shift <= 6 && e + 3 < clk1 && e - 4 > sop2 &&
                ub_state(s_rx2, e + 3) == LS_SE0 && ub_state(s_rx2, e - 4) != LS_SE0;

    // Fast decoding of pass 1 failed - try the slow variants, then pass 2.
    if (!ok) {
        ub_decode(phy_rxbuf(), clk, 0, &s_pkt); // slow, but handles glitches on both lines
        ok = s_pkt.status == 0 && s_pkt.pid == pk.pid;
    }
    if (!ok) {
        ub_decode(s_rx2, clk1, 0, &s_pkt);
        ok = s_pkt.status == 0 && s_pkt.pid == pk.pid;
    }
    IN_MAX(3, esp_timer_get_time() - t2);
    trace_ev(TR_IN_DEC, ok);
    s_t_total[1] += esp_timer_get_time() - t0;
    // The data is intact (CRC matches) - return it even if the repeat was shifted: the printer's response delay
    // jitters by more than a bit. If the device did not hear our ACK it will resend the same packet with the same
    // DATA0/DATA1 and the caller will drop it by toggle - exactly what a regular host does.
    if (ok && !same) {
        s_stat_shift++;
    }
    if (!ok) {
        s_stat_err++;
        if (g_verbose) {
            uh_printf("  IN: repeat %s, data %s (sop %d/%d eop %d)\r\n", same ? "matched" : "DID NOT match",
                       ok ? "intact" : "corrupted", pk.sop, sop2, pk.eop);
        }
        // The device got the ACK but we have no data: the packet is lost, but the toggle must be flipped,
        // otherwise the next packet would be dropped as a duplicate.
        if (same && !ok) {
            *pid = pk.pid;
            return UH_LOST;
        }
        return UH_EIO;
    }
    if (s_pkt.len > maxlen) {
        return UH_EPROTO; // babble
    }
    memcpy(buf, s_pkt.data, s_pkt.len);
    *len = s_pkt.len;
    *pid = pk.pid;
    if (g_verbose > 1) {
        uh_printf("  IN a%d e%d -> %s[%d] end=%d\r\n", addr, ep, usb_pid_name(pk.pid), s_pkt.len, pk.end);
    }
    return UH_OK;
}

/* ---------------- transfers ---------------- */

static int retry_out(uint8_t addr, uint8_t ep, int toggle, const uint8_t *d, int len, int64_t deadline, bool setup)
{
    int errs = 0, naks = 0;
    for (;;) {
        uh_lock();
        int r = setup ? uh_setup(addr, d) : uh_out(addr, ep, toggle, d, len);
        uh_unlock();
        if (r == UH_OK || r == UH_STALL) {
            return r;
        }
        if (r == UH_NAK) {
            if (++naks % 64 == 0) {
                vTaskDelay(1);
            }
        } else if (++errs >= 3) {
            return r;
        }
        if (esp_timer_get_time() > deadline) {
            return UH_TIMEOUT;
        }
    }
}

static int retry_in(uint8_t addr, uint8_t ep, uint8_t *buf, int maxlen, int *len, uint8_t *pid, int64_t deadline)
{
    int errs = 0, naks = 0;
    for (;;) {
        uh_lock();
        int r = uh_in(addr, ep, buf, maxlen, len, pid);
        uh_unlock();
        if (r == UH_OK || r == UH_STALL || r == UH_LOST) { // do not retry LOST: the device has already moved on to the next packet
            return r;
        }
        if (r == UH_NAK) {
            if (++naks % 64 == 0) {
                vTaskDelay(1);
            }
        } else if (++errs >= 3) {
            return r;
        }
        if (esp_timer_get_time() > deadline) {
            return UH_TIMEOUT;
        }
    }
}

int uh_control(uint8_t addr, const uint8_t setup[8], uint8_t *data, int *actual, int timeout_ms)
{
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    int mps = g_dev.mps0 ? g_dev.mps0 : 8;
    int wlen = setup[6] | (setup[7] << 8);
    bool in = setup[0] & 0x80;
    int done = 0;
    if (actual) {
        *actual = 0;
    }

    int r = retry_out(addr, 0, 0, setup, 8, deadline, true);
    if (r != UH_OK) {
        return r;
    }
    int toggle = 1;
    if (wlen && in) {
        while (done < wlen) {
            int l = 0;
            uint8_t pid;
            uint8_t tmp[64];
            r = retry_in(addr, 0, tmp, mps, &l, &pid, deadline);
            if (r != UH_OK) {
                return r;
            }
            if ((pid == PID_DATA1) != toggle) {
                continue; // repeat of an already received packet (the device did not hear our ACK)
            }
            toggle ^= 1;
            int c = l < wlen - done ? l : wlen - done;
            memcpy(data + done, tmp, c);
            done += c;
            if (l < mps) {
                break;
            }
        }
    } else if (wlen) {
        while (done < wlen) {
            int c = wlen - done < mps ? wlen - done : mps;
            r = retry_out(addr, 0, toggle, data + done, c, deadline, false);
            if (r != UH_OK) {
                return r;
            }
            toggle ^= 1;
            done += c;
        }
    }
    // Status stage: zero-length DATA1 packet in the opposite direction.
    if (in && wlen) {
        r = retry_out(addr, 0, 1, NULL, 0, deadline, false);
    } else {
        int l = 0;
        uint8_t pid, tmp[8];
        r = retry_in(addr, 0, tmp, 8, &l, &pid, deadline);
        if (r == UH_OK && l != 0) {
            r = UH_EPROTO;
        }
    }
    if (actual) {
        *actual = done;
    }
    return r;
}

int uh_bulk_out(uint8_t ep, const uint8_t *data, int len, int timeout_ms)
{
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    int mps = g_dev.mps_out[ep & 0xF] ? g_dev.mps_out[ep & 0xF] : 64;
    int done = 0;
    bool zlp = (len == 0);
    while (done < len || zlp) {
        int c = len - done < mps ? len - done : mps;
        int r = retry_out(g_dev.addr, ep & 0xF, g_dev.toggle_out[ep & 0xF], data + done, c, deadline, false);
        if (r != UH_OK) {
            return r;
        }
        g_dev.toggle_out[ep & 0xF] ^= 1;
        done += c;
        zlp = false;
    }
    return UH_OK;
}

int uh_bulk_in(uint8_t ep, uint8_t *data, int maxlen, int *actual, int timeout_ms)
{
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    int e = ep & 0xF;
    int mps = g_dev.mps_in[e] ? g_dev.mps_in[e] : 64;
    int done = 0;
    while (done < maxlen) {
        uint8_t tmp[64];
        int l = 0;
        uint8_t pid;
        int r = retry_in(g_dev.addr, e, tmp, mps, &l, &pid, deadline);
        if (r != UH_OK) {
            if (r == UH_LOST) {
                g_dev.toggle_in[e] ^= 1;
            }
            *actual = done;
            return (r == UH_TIMEOUT && done) ? UH_OK : r;
        }
        if ((pid == PID_DATA1) != g_dev.toggle_in[e]) {
            continue;
        }
        g_dev.toggle_in[e] ^= 1;
        int c = l < maxlen - done ? l : maxlen - done;
        memcpy(data + done, tmp, c);
        done += c;
        if (l < mps) {
            break;
        }
    }
    *actual = done;
    return UH_OK;
}

/* ---------------- reset and enumeration ---------------- */

int uh_bus_reset(void)
{
    uh_out_invalidate();
    if (!phy_pins_taken()) {
        phy_take_pins();
    }
    uh_lock();
    s_running = false;
    phy_drive(LS_SE0);
    uh_unlock();
    vTaskDelay(pdMS_TO_TICKS(20));
    uh_lock();
    phy_drive(LS_J);
    esp_rom_delay_us(2);
    phy_float();
    s_last_sof = 0;
    s_running = true;
    uh_unlock();
    vTaskDelay(pdMS_TO_TICKS(20)); // the device recovers after the reset, SOFs are running
    return UH_OK;
}

void uh_parse_config(void)
{
    memset(g_dev.mps_in, 0, sizeof(g_dev.mps_in));
    memset(g_dev.mps_out, 0, sizeof(g_dev.mps_out));
    int i = 0;
    while (i + 2 <= g_dev.cfg_len) {
        int l = g_dev.cfg_desc[i];
        int t = g_dev.cfg_desc[i + 1];
        if (l < 2) {
            break;
        }
        if (t == 5 && l >= 7) { // endpoint
            uint8_t a = g_dev.cfg_desc[i + 2];
            int mps = g_dev.cfg_desc[i + 4] | (g_dev.cfg_desc[i + 5] << 8);
            int type = g_dev.cfg_desc[i + 3] & 3;
            if (a & 0x80) {
                g_dev.mps_in[a & 0xF] = mps;
                g_dev.type_in[a & 0xF] = type;
                g_dev.interval_in[a & 0xF] = g_dev.cfg_desc[i + 6];
            } else {
                g_dev.mps_out[a & 0xF] = mps;
                g_dev.type_out[a & 0xF] = type;
                g_dev.interval_out[a & 0xF] = g_dev.cfg_desc[i + 6];
            }
        }
        i += l;
    }
}

int uh_enumerate(void)
{
    int dp, dm;
    if (!phy_pins_taken()) {
        phy_take_pins();
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    phy_lines(&dp, &dm);
    if (!dp && !dm) {
        uh_printf("no device connected (D+ and D- are low)\r\n");
        return UH_NODEV;
    }
    if (dm && !dp) {
        uh_printf("low speed device (pull-up on D-) - not supported\r\n");
        return UH_NODEV;
    }
    memset(&g_dev, 0, sizeof(g_dev));
    uh_bus_reset();

    uint8_t buf[64];
    int n = 0;
    // Discover bMaxPacketSize0 with a short request before assuming the EP0 packet size.
    uint8_t gd[8] = { 0x80, 6, 0, 1, 0, 0, 8, 0 };
    g_dev.mps0 = 8;
    int r = uh_control(0, gd, buf, &n, 500);
    if (r != UH_OK || n < 8) {
        uh_printf("GET_DESCRIPTOR(dev) at address 0: %s, n=%d\r\n", uh_err(r), n);
        return r ? r : UH_EPROTO;
    }
    if (buf[7] != 8 && buf[7] != 16 && buf[7] != 32 && buf[7] != 64) {
        uh_printf("Invalid EP0 max packet size: %u\r\n", (unsigned)buf[7]);
        return UH_EPROTO;
    }
    g_dev.mps0 = buf[7];
    uh_printf("mps0=%d\r\n", g_dev.mps0);

    uh_bus_reset();
    uint8_t sa[8] = { 0x00, 5, 1, 0, 0, 0, 0, 0 };
    r = uh_control(0, sa, NULL, NULL, 500);
    if (r != UH_OK) {
        uh_printf("SET_ADDRESS: %s\r\n", uh_err(r));
        return r;
    }
    g_dev.addr = 1;
    vTaskDelay(pdMS_TO_TICKS(10));

    gd[6] = 18;
    r = uh_control(1, gd, g_dev.dev_desc, &n, 500);
    if (r != UH_OK || n != 18) {
        uh_printf("GET_DESCRIPTOR(dev): %s n=%d\r\n", uh_err(r), n);
        return r ? r : UH_EPROTO;
    }
    uint8_t gc[8] = { 0x80, 6, 0, 2, 0, 0, 9, 0 };
    r = uh_control(1, gc, g_dev.cfg_desc, &n, 500);
    if (r != UH_OK || n < 9) {
        uh_printf("GET_DESCRIPTOR(cfg): %s\r\n", uh_err(r));
        return r ? r : UH_EPROTO;
    }
    int total = g_dev.cfg_desc[2] | (g_dev.cfg_desc[3] << 8);
    if (total > (int)sizeof(g_dev.cfg_desc)) {
        total = sizeof(g_dev.cfg_desc);
    }
    gc[6] = total & 0xFF;
    gc[7] = total >> 8;
    r = uh_control(1, gc, g_dev.cfg_desc, &n, 1000);
    if (r != UH_OK) {
        uh_printf("GET_DESCRIPTOR(cfg full): %s\r\n", uh_err(r));
        return r;
    }
    g_dev.cfg_len = n;
    uh_parse_config();
    g_dev.present = true;
    const uint8_t *d = g_dev.dev_desc;
    uh_printf("device %04x:%04x usb%x.%02x class %02x, configuration %d bytes\r\n",
               d[8] | (d[9] << 8), d[10] | (d[11] << 8), d[3], d[2], d[4], n);
    return UH_OK;
}

/* ---------------- console commands ---------------- */

static void cmd_lines(int argc, char **argv)
{
    int dp, dm;
    phy_lines(&dp, &dm);
    uh_printf("D+=%d D-=%d (pins %s)\r\n", dp, dm, phy_pins_taken() ? "owned by host" : "owned by USB-JTAG");
}

static void cmd_take(int argc, char **argv) { phy_take_pins(); }

static void cmd_jtag(int argc, char **argv)
{
    uh_lock();
    s_running = false;
    phy_release_pins();
    uh_unlock();
}

static void cmd_reset(int argc, char **argv)
{
    uh_bus_reset();
    uh_printf("bus reset done, SOFs running\r\n");
}

void uh_stop_sof(void)
{
    uh_lock();
    s_running = false;
    uh_unlock();
}

static void cmd_stop(int argc, char **argv)
{
    uh_stop_sof();
    uh_printf("SOFs stopped\r\n");
}

static void cmd_probe(int argc, char **argv)
{
    // Minimal check: reset, SETUP GET_DESCRIPTOR(8) at address 0, IN, status - all with a verbose log.
    int v = g_verbose;
    g_verbose = 2;
    uh_bus_reset();
    uint8_t gd[8] = { 0x80, 6, 0, 1, 0, 0, 8, 0 };
    uh_lock();
    int r = uh_setup(0, gd);
    uh_printf("SETUP -> %s\r\n", uh_err(r));
    if (r == UH_OK) {
        uint8_t buf[64];
        int l = 0;
        uint8_t pid;
        for (int i = 0; i < 20; i++) {
            r = uh_in(0, 0, buf, 8, &l, &pid);
            if (r != UH_NAK) {
                break;
            }
        }
        uh_printf("IN -> %s\r\n", uh_err(r));
        if (r == UH_OK) {
            uh_hexdump(buf, l);
            r = uh_out(0, 0, 1, NULL, 0);
            uh_printf("status OUT ZLP -> %s\r\n", uh_err(r));
        }
    }
    uh_unlock();
    g_verbose = v;
}

static void cmd_enum(int argc, char **argv)
{
    int r = uh_enumerate();
    uh_printf("enumeration: %s\r\n", uh_err(r));
}

static void cmd_desc(int argc, char **argv)
{
    if (!g_dev.present) {
        uh_printf("no device\r\n");
        return;
    }
    uh_printf("device:\r\n");
    uh_hexdump(g_dev.dev_desc, 18);
    uh_printf("config:\r\n");
    uh_hexdump(g_dev.cfg_desc, g_dev.cfg_len);
    for (int e = 0; e < 16; e++) {
        if (g_dev.mps_in[e]) {
            uh_printf("  EP%d IN  mps=%d type=%d\r\n", e, g_dev.mps_in[e], g_dev.type_in[e]);
        }
        if (g_dev.mps_out[e]) {
            uh_printf("  EP%d OUT mps=%d type=%d\r\n", e, g_dev.mps_out[e], g_dev.type_out[e]);
        }
    }
}

static void cmd_ctl(int argc, char **argv)
{
    // ctl bmRequestType bRequest wValue wIndex wLength (hex)
    if (argc < 6) {
        uh_printf("ctl rt req value index length (hex)\r\n");
        return;
    }
    uint8_t s[8];
    s[0] = strtol(argv[1], NULL, 16);
    s[1] = strtol(argv[2], NULL, 16);
    int v = strtol(argv[3], NULL, 16), ix = strtol(argv[4], NULL, 16), l = strtol(argv[5], NULL, 16);
    s[2] = v; s[3] = v >> 8; s[4] = ix; s[5] = ix >> 8; s[6] = l; s[7] = l >> 8;
    static uint8_t buf[512];
    int n = 0;
    int r = uh_control(g_dev.addr, s, buf, &n, 1000);
    uh_printf("-> %s, %d bytes\r\n", uh_err(r), n);
    if (n) {
        uh_hexdump(buf, n);
    }
}

static void cmd_stat(int argc, char **argv)
{
    uh_printf("transactions %lu, errors %lu, NAK %lu, SOF %lu, frame %u, SOF %s\r\n",
               (unsigned long)s_stat_xact, (unsigned long)s_stat_err, (unsigned long)s_stat_nak,
               (unsigned long)s_stat_sof, s_frame, s_running ? "running" : "stopped");
    uh_printf("IN with shifted repeat (accepted by CRC): %lu\r\n", (unsigned long)s_stat_shift);
    uh_printf("TX FIFO underruns %lu, RX FIFO overruns %lu\r\n", (unsigned long)g_phy_tx_underruns,
               (unsigned long)g_phy_rx_overruns);
    uh_printf("max interval between SOFs %ld us, pauses > 3 ms (possible suspend): %lu\r\n",
               (long)s_max_sof_gap, (unsigned long)s_sof_gaps_3ms);
    uh_printf("  SOF task: max between wake-ups %ld us, max bus wait %ld us\r\n",
               (long)s_max_wake_gap, (long)s_max_mutex_wait);
    uh_printf("  longest bus hold by caller %p: %ld us\r\n", s_max_hold_caller, (long)s_max_hold);
    uh_printf("  hardware wait: max %lld us, max polling gap (CPU taken away) %lld us\r\n",
               g_phy_max_wait, g_phy_max_stall);
    uh_printf("  IN max by part: pass 1 %lld, pass 2 prep %lld, SCT %lld, pass 2 decode %lld us\r\n",
               s_in_max[0], s_in_max[1], s_in_max[2], s_in_max[3]);
    uh_printf("  IN average by part: pass 1 %lld (with data %lu times), pass 2 prep %lld, SCT %lld, pass 2 check %lld us\r\n",
               s_in_cnt[0] ? s_in_sum[0] / s_in_cnt[0] : 0, (unsigned long)s_in_cnt[1],
               s_in_cnt[1] ? s_in_sum[1] / s_in_cnt[1] : 0, s_in_cnt[2] ? s_in_sum[2] / s_in_cnt[2] : 0,
               s_in_cnt[3] ? s_in_sum[3] / s_in_cnt[3] : 0);
    uh_printf("  OUT bursts: %lu bursts, %lu packets on average; resends without re-rendering %lu; budget %d us\r\n",
               (unsigned long)g_burst_n, (unsigned long)(g_burst_n ? g_burst_pkts / g_burst_n : 0),
               (unsigned long)g_out_reuse, g_burst_us);
    if (s_ob_n) {
        uh_printf("  OUT packet in a burst, us: render %lld, start %lld, next %lld, bus wait %lld, handshake %lld"
                   " (full decoder %lu times)\r\n",
                   s_ob_prep / s_ob_n, s_ob_start / s_ob_n, s_ob_next / s_ob_n, s_ob_wait / s_ob_n, s_ob_dec / s_ob_n,
                   (unsigned long)s_ob_slow_dec);
    }
    if (s_hs_sop_n) {
        uh_printf("  device handshake on OUT after %d..%d clocks (average %lld)\r\n", s_hs_sop_min, s_hs_sop_max,
                   s_hs_sop_sum / s_hs_sop_n);
    }
    if (argc > 1) {
        s_ob_prep = s_ob_start = s_ob_next = s_ob_wait = s_ob_dec = 0;
        s_ob_n = s_ob_slow_dec = 0;
        s_hs_sop_min = 1 << 30;
        s_hs_sop_max = 0;
        s_hs_sop_sum = 0;
        s_hs_sop_n = 0;
    }
    if (s_x_n) {
        uh_printf("  transaction average: render %lld, hardware %lld, decode %lld us (%lu total)\r\n",
                   s_x_render / s_x_n, s_x_hw / s_x_n, s_x_decode / s_x_n, (unsigned long)s_x_n);
    }
    if (argc > 1) {
        s_x_render = s_x_hw = s_x_decode = 0;
        s_x_n = 0;
        memset(s_in_sum, 0, sizeof(s_in_sum));
        memset(s_in_cnt, 0, sizeof(s_in_cnt));
        memset(s_in_max, 0, sizeof(s_in_max));
    }
    for (int d = 0; d < 2; d++) {
        if (s_t_n[d]) {
            uh_printf("  %s: transactions %lu, average %lld us, of which hardware %lld us\r\n", d ? "IN " : "OUT",
                       (unsigned long)s_t_n[d], s_t_total[d] / s_t_n[d], s_t_hw[d] / s_t_n[d]);
        }
    }
    if (argc > 1) { // "stat reset"
        memset(s_t_total, 0, sizeof(s_t_total));
        memset(s_t_hw, 0, sizeof(s_t_hw));
        memset(s_t_n, 0, sizeof(s_t_n));
        s_max_sof_gap = 0;
        s_sof_gaps_3ms = 0;
        s_max_wake_gap = 0;
        s_max_mutex_wait = 0;
        s_max_hold = 0;
        g_phy_max_wait = 0;
        g_phy_max_stall = 0;
    }
}

static void cmd_set(int argc, char **argv)
{
    if (argc == 3) {
        int v = atoi(argv[2]);
        if (!strcmp(argv[1], "verbose")) {
            g_verbose = v;
        } else if (!strcmp(argv[1], "margin")) {
            g_ack_margin = v;
        } else if (!strcmp(argv[1], "gap")) {
            g_sct_gap = v;
        } else if (!strcmp(argv[1], "prep")) {
            g_phy_prep = v;
            phy_hard_reset();
        } else if (!strcmp(argv[1], "prefill")) {
            g_phy_prefill_us = v;
        } else if (!strcmp(argv[1], "dpinv")) {
            g_dp_inv = v;
            phy_hard_reset();
            if (phy_pins_taken()) {
                phy_float();
            }
        } else if (!strcmp(argv[1], "map")) {
            g_line_map = v;
        } else if (!strcmp(argv[1], "backoff")) {
            g_nak_backoff_max = v < 50 ? 50 : v;
        } else if (!strcmp(argv[1], "batch")) {
            g_ret_batch_ms = v;
        } else if (!strcmp(argv[1], "fastout")) {
            g_fast_out = v ? ub_render_out_check() == 0 : 0;
        } else if (!strcmp(argv[1], "wb")) {
            g_wb = v;
        } else if (!strcmp(argv[1], "inovl")) {
            g_in_overlap = v;
        } else if (!strcmp(argv[1], "burst")) {
            g_burst_us = v;
        } else {
            uh_printf("unknown parameter\r\n");
        }
    }
    uh_printf("verbose=%d margin=%d gap=%d map=%d prefill=%d prep=%d dpinv=%d backoff=%d burst=%d inovl=%d wb=%d\r\n", g_verbose,
               g_ack_margin, g_sct_gap, g_line_map, g_phy_prefill_us, g_phy_prep, g_dp_inv, g_nak_backoff_max,
               g_burst_us, g_in_overlap, g_wb);
}

void uh_init(void)
{
    s_bus = xSemaphoreCreateMutex();
    phy_init();
    // the fast OUT encoder is enabled only if it matches the regular one byte for byte
    int bad = ub_render_out_check();
    g_fast_out = bad == 0;
    ESP_LOGI("host", "fast OUT encoder: %s", bad == 0 ? "check passed, enabled" : "MISMATCH, disabled");
    if (bad) {
        ESP_LOGW("host", "OUT encoder: mismatch at iteration %d", bad);
    }
    xTaskCreate(sof_task, "sof", 3072, NULL, configMAX_PRIORITIES - 1, NULL);
    uh_cmd_register("lines", "D+/D- levels", cmd_lines);
    uh_cmd_register("take", "take the pins from USB-JTAG", cmd_take);
    uh_cmd_register("jtag", "give the pins back to USB-JTAG (for flashing over USB)", cmd_jtag);
    uh_cmd_register("reset", "USB bus reset (SE0 20 ms) and start SOFs", cmd_reset);
    uh_cmd_register("stop", "stop SOFs", cmd_stop);
    uh_cmd_register("probe", "reset + GET_DESCRIPTOR(8) with a verbose log", cmd_probe);
    uh_cmd_register("enum", "full device enumeration", cmd_enum);
    uh_cmd_register("desc", "show descriptors", cmd_desc);
    uh_cmd_register("ctl", "control request: ctl rt req val idx len (hex)", cmd_ctl);
    uh_cmd_register("stat", "counters", cmd_stat);
    uh_cmd_register("set", "set verbose|margin|gap|map N", cmd_set);
}
