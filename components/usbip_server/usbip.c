// USB/IP server (tcp/3240), one client, one device (busid 1-1).
// Client: Linux `usbip attach -r <ip> -b 1-1`, Windows - usbip-win2.
//
// The network task reads commands and queues URBs; the worker task spins over the queue:
// one transaction per URB per pass, on NAK move on to the next. So a pending bulk IN
// (e.g. CDC waiting for data) does not block OUT on another endpoint.
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "lwip/sockets.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_log.h"
#include "usb_host.h"
#include "usbip.h"
#include "usb_line.h"
#include "uh_console.h"
#include "trace.h"

static const char *TAG = "usbip";

#define USBIP_PORT 3240
#define USBIP_VERSION 0x0111

#define OP_REQ_DEVLIST 0x8005
#define OP_REP_DEVLIST 0x0005
#define OP_REQ_IMPORT  0x8003
#define OP_REP_IMPORT  0x0003

#define CMD_SUBMIT 1
#define CMD_UNLINK 2
#define RET_SUBMIT 3
#define RET_UNLINK 4

#define URB_SHORT_NOT_OK 0x0001
#define URB_ZERO_PACKET  0x0040

#define E_PIPE   32
#define E_PROTO  71
#define E_CONNRESET 104
#define E_TIMEDOUT 110
#define E_NOMEM 12

#define MAX_URB_BUF (16 * 1024)
// OUT data received from the network but not yet handed to the device. A printer takes it slower
// than it arrives over Wi-Fi (HPLIP URBs are ~14 KB): without a limit the heap ran out, malloc
// returned NULL and the receive wrote through a null pointer. Above the limit the server stops
// reading the socket - TCP throttles the client by itself.
// Do not check free heap here: while the socket is not read, unread TCP data (up to the window,
// 16 KB) sits in the same heap and nothing gets freed - such a wait just ran into the timeout.
#define OUT_INFLIGHT_MAX (16 * 1024)
static volatile int s_out_inflight;
static uint32_t s_out_waits, s_nomem;
static int64_t s_out_wait_us;

// Bulk OUT in chunks from a static block pool + early completion (write-behind).
// Blocks: the heap gets fragmented, and 16 contiguous KB for a URB (what HPLIP sends) were not always there.
// Early completion: the client writes synchronously (next URB only after the previous one completes), so
// RET_SUBMIT is sent as soon as the data is in the blocks, not when the device has taken it: network and bus
// work in parallel, like a network print server. A device error (STALL etc.) is remembered
// and returned on the next OUT of that endpoint.
#define WB_BLK 4096   // a multiple of any FS endpoint packet size (up to 64 bytes)
#define WB_NBLK 4
static uint8_t s_wb_pool[WB_NBLK][WB_BLK] __attribute__((aligned(4)));
static QueueHandle_t s_wb_free;       // indices of free blocks
static volatile int s_ep_err[16];     // deferred error of an OUT endpoint (negative errno)
static uint32_t s_wb_key = 0x80000000; // chunk keys for the packet preparation slots
static uint32_t s_wb_urbs, s_wb_chunks, s_wb_errs;
static int64_t s_wb_wait_us;
#define MAX_URBS 16

typedef struct urb {
    struct urb *next;
    uint32_t seqnum;
    uint32_t dir;      // 0 out, 1 in
    uint32_t ep;
    uint32_t flags;
    int32_t len;
    bool out_held;     // len is counted in s_out_inflight
    uint8_t blk;       // OUT chunk from the pool: block index + 1 (0 - regular URB)
    uint32_t key;      // data key for the OUT packet preparation slots
    int32_t done;
    uint8_t setup[8];
    bool zlp_sent;
    uint8_t *buf;
    int64_t t_sub;     // when SUBMIT arrived (for latency measurement)
    int status;        // result for RET_SUBMIT
    bool unlinked;     // client cancelled it while the worker task was working on it
    uint32_t unlink_seq;
} urb_t;

typedef struct {
    urb_t *u;          // freed after sending
    bool submit;       // send RET_SUBMIT for u
    bool unlink;       // send RET_UNLINK
    uint32_t unlink_seq;
    int unlink_status;
} ret_item_t;

static urb_t *s_q;              // queue of pending URBs
static urb_t *s_cur;            // URB the worker task is processing right now
static volatile bool s_flush;   // client left - the worker task must clear the queue
static SemaphoreHandle_t s_qlock;
static SemaphoreHandle_t s_txlock;
static TaskHandle_t s_worker;
static volatile int s_sock = -1;
static volatile bool s_attached;

bool usbip_attached(void) { return s_attached; }
static uint32_t s_cnt_submit, s_cnt_done, s_cnt_unlink;
// Measurements: SUBMIT->RET latency per direction, IN queue depth at RET time, worker task idling.
static int64_t s_lat_sum[2], s_lat_max[2];
static uint32_t s_lat_n[2], s_in_depth_sum, s_in_starved, s_idle_sleeps;
static uint64_t s_bytes[2];
static int64_t s_send_sum, s_send_max; // time spent sending RET to TCP
static QueueHandle_t s_retq;           // completed URBs for the sender task
static int64_t s_ep_next[2][16];       // [in/out][endpoint]: do not poll before this time
static int s_ep_backoff[2][16];        // current pause after NAK, us
// Histogram of gaps between IN data packets: <0.5, <1, <2, <4, >=4 ms
static uint32_t s_in_gap_hist[5], s_in_polls, s_in_data_n;
static uint64_t s_in_polls_between, s_in_since_poll;
static int64_t s_in_last_data, s_in_last_poll;
// Where the worker task's time goes: 0 - URB steps, 1 - vTaskDelay, 2 - taskYIELD, 3 - waiting for URBs, 4 - rest
static int64_t s_wt[5];
static int64_t s_in_present[2], s_prev_iter; // [0] - no bulk IN URB queued, [1] - some queued
static int s_prev_has_in;

static inline void put32(uint8_t *p, uint32_t v) { p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v; }
static inline void put16(uint8_t *p, uint16_t v) { p[0] = v >> 8; p[1] = v; }
static inline uint32_t get32(const uint8_t *p) { return (p[0] << 24) | (p[1] << 16) | (p[2] << 8) | p[3]; }
static inline uint16_t get16(const uint8_t *p) { return (p[0] << 8) | p[1]; }

static int recv_all(int s, void *buf, int len)
{
    uint8_t *p = buf;
    while (len > 0) {
        int n = recv(s, p, len, 0);
        if (n <= 0) {
            return -1;
        }
        p += n;
        len -= n;
    }
    return 0;
}

static int send_all(int s, const void *buf, int len)
{
    const uint8_t *p = buf;
    while (len > 0) {
        int n = send(s, p, len, 0);
        if (n <= 0) {
            return -1;
        }
        p += n;
        len -= n;
    }
    return 0;
}

// usbip_usb_device, 312 bytes
static void fill_udev(uint8_t *d)
{
    memset(d, 0, 312);
    strcpy((char *)d, "/sys/devices/platform/soft-usb-host/usb1/1-1");
    strcpy((char *)d + 256, "1-1");
    put32(d + 288, 1);           // busnum
    put32(d + 292, 2);           // devnum
    put32(d + 296, 2);           // speed: USB_SPEED_FULL
    const uint8_t *dd = g_dev.dev_desc;
    put16(d + 300, dd[8] | (dd[9] << 8));
    put16(d + 302, dd[10] | (dd[11] << 8));
    put16(d + 304, dd[12] | (dd[13] << 8));
    d[306] = dd[4];
    d[307] = dd[5];
    d[308] = dd[6];
    d[309] = g_dev.configured ? g_dev.cfg_desc[5] : 0;
    d[310] = dd[17];
    d[311] = g_dev.cfg_len >= 5 ? g_dev.cfg_desc[4] : 0;
}

// Replies accumulate in one buffer and go out in a single send(): otherwise every RET is two tiny TCP segments
// (48-byte header and data), and over Wi-Fi we hit the packets-per-second limit rather than bytes.
static uint8_t s_out[4096];
static int s_out_len;

static void out_flush(void)
{
    if (!s_out_len) {
        return;
    }
    int64_t ts = esp_timer_get_time();
    trace_ev(TR_RET, s_out_len);
    xSemaphoreTake(s_txlock, portMAX_DELAY);
    if (s_sock >= 0) {
        send_all(s_sock, s_out, s_out_len);
    }
    trace_ev(TR_RET_DONE, 0);
    xSemaphoreGive(s_txlock);
    int64_t tsend = esp_timer_get_time() - ts;
    s_send_sum += tsend;
    if (tsend > s_send_max) {
        s_send_max = tsend;
    }
    s_out_len = 0;
}

static void out_put(const void *d, int len)
{
    if (s_out_len + len > (int)sizeof(s_out)) {
        out_flush();
    }
    if (len > (int)sizeof(s_out)) {
        xSemaphoreTake(s_txlock, portMAX_DELAY);
        if (s_sock >= 0) {
            send_all(s_sock, d, len);
        }
        xSemaphoreGive(s_txlock);
        return;
    }
    memcpy(s_out + s_out_len, d, len);
    s_out_len += len;
}

static void send_ret_submit(urb_t *u, int status)
{
    uint8_t h[48] = { 0 };
    put32(h, RET_SUBMIT);
    put32(h + 4, u->seqnum);
    put32(h + 20, (uint32_t)status);
    int alen = (status == 0 || u->dir) ? u->done : 0;
    put32(h + 24, alen);
    out_put(h, 48);
    if (u->dir && alen > 0) {
        out_put(u->buf, alen);
    }
    s_cnt_done++;
    if ((u->ep & 0xF) != 0 && status == 0) {
        int d = u->dir ? 1 : 0;
        int64_t lat = esp_timer_get_time() - u->t_sub;
        s_lat_sum[d] += lat;
        s_lat_n[d]++;
        s_bytes[d] += u->done;
        if (lat > s_lat_max[d]) {
            s_lat_max[d] = lat;
        }
        if (d) {
            // how many more IN URBs of this endpoint are waiting: 0 - client does not keep up sending new ones (network)
            int depth = 0;
            xSemaphoreTake(s_qlock, portMAX_DELAY);
            for (urb_t *v = s_q; v; v = v->next) {
                if (v != u && v->dir && (v->ep & 0xF) == (u->ep & 0xF)) {
                    depth++;
                }
            }
            xSemaphoreGive(s_qlock);
            s_in_depth_sum += depth;
            if (depth == 0) {
                s_in_starved++;
            }
        }
    }
    if (g_verbose > 1) {
        uh_printf("RET #%lu ep%lu %s status %d len %d", (unsigned long)u->seqnum, (unsigned long)(u->ep & 0xF),
                   u->dir ? "IN" : "OUT", status, (int)u->done);
        if ((u->ep & 0xF) == 0) {
            uh_printf(" setup %02x %02x %02x%02x", u->setup[0], u->setup[1], u->setup[3], u->setup[2]);
        }
        uh_printf("\r\n");
        if (u->done > 0) {
            uh_hexdump(u->buf, u->done > 32 ? 32 : u->done);
        }
    }
}

static void q_remove(urb_t *u)
{
    for (urb_t **pp = &s_q; *pp; pp = &(*pp)->next) {
        if (*pp == u) {
            *pp = u->next;
            return;
        }
    }
}

// Accounting of URBs in memory: a leak looked like free memory slowly vanishing and Wi-Fi dying.
volatile int g_urb_count, g_urb_bytes;

static void urb_free(urb_t *u)
{
    // the counters are touched by several tasks: non-atomic ++/-- lost updates (URB count of -1 was seen)
    __atomic_fetch_sub(&g_urb_count, 1, __ATOMIC_RELAXED);
    __atomic_fetch_sub(&g_urb_bytes, u->len > 0 ? u->len : 1, __ATOMIC_RELAXED);
    if (u->out_held) {
        __atomic_fetch_sub(&s_out_inflight, u->len, __ATOMIC_RELAXED);
    }
    if (u->blk) {
        uint8_t i = u->blk - 1;
        xQueueSend(s_wb_free, &i, 0);
    } else {
        free(u->buf);
    }
    free(u);
}

// Interception of standard requests that change endpoint state.
static void carry_clear(int ep);

static void control_side_effects(const uint8_t *s)
{
    uint8_t rt = s[0], req = s[1];
    if (rt == 0x00 && req == 9) {          // SET_CONFIGURATION
        memset(g_dev.toggle_in, 0, sizeof(g_dev.toggle_in));
        memset(g_dev.toggle_out, 0, sizeof(g_dev.toggle_out));
        carry_clear(-1);
        g_dev.configured = s[2] != 0;
    } else if (rt == 0x01 && req == 11) {  // SET_INTERFACE: toggles reset only for this interface's endpoints
        int ifn = s[4], cur = -1;
        for (int i = 0; i + 2 <= g_dev.cfg_len;) {
            int l = g_dev.cfg_desc[i];
            if (l < 2) {
                break;
            }
            if (g_dev.cfg_desc[i + 1] == 4 && l >= 9) {
                cur = g_dev.cfg_desc[i + 2];
            } else if (g_dev.cfg_desc[i + 1] == 5 && l >= 7 && cur == ifn) {
                uint8_t a = g_dev.cfg_desc[i + 2];
                if (a & 0x80) {
                    g_dev.toggle_in[a & 0xF] = 0;
                    carry_clear(a);
                } else {
                    g_dev.toggle_out[a & 0xF] = 0;
                }
            }
            i += l;
        }
    } else if (rt == 0x02 && req == 1 && s[2] == 0) { // CLEAR_FEATURE(ENDPOINT_HALT)
        uint8_t ep = s[4];
        if (ep & 0x80) {
            g_dev.toggle_in[ep & 0xF] = 0;
            carry_clear(ep);
        } else {
            g_dev.toggle_out[ep & 0xF] = 0;
        }
    }
}

static int errno_of(int r)
{
    switch (r) {
    case UH_STALL: return -E_PIPE;
    case UH_TIMEOUT: return -E_TIMEDOUT;
    default: return -E_PROTO;
    }
}

static int in_one(urb_t *u, int ep, int mps, bool *progress);

// One URB processing step. Returns: 1 - completed (reply sent), 0 - progressed/NAK.
static int urb_step(urb_t *u, bool *progress)
{
    int ep = u->ep & 0xF;
    if (ep == 0) {
        int actual = 0;
        int r = uh_control(g_dev.addr, u->setup, u->buf, &actual, 2000);
        *progress = true;
        if (r == UH_OK) {
            control_side_effects(u->setup);
            u->done = actual;
            u->status = 0;
        } else {
            u->done = 0;
            u->status = errno_of(r);
        }
        return 1;
    }
    if (u->dir == 0) {
        if (u->blk && s_ep_err[ep]) {
            u->status = s_ep_err[ep]; // the URB this chunk belongs to has already failed - drop the rest
            return 1;
        }
        int mps = g_dev.mps_out[ep] ? g_dev.mps_out[ep] : 64;
        int c = u->len - u->done < mps ? u->len - u->done : mps;
        // Zero-length packet: the URB itself is empty, or URB_ZERO_PACKET and length is a multiple of mps.
        bool want_zlp = u->len == 0 || ((u->flags & URB_ZERO_PACKET) && u->len % mps == 0);
        (void)c;
        // As a burst: several packets per bus lock, the next one is prepared while the current is on the wire.
        int done = u->done, toggle = g_dev.toggle_out[ep];
        bool zlp = u->zlp_sent;
        uh_lock();
        int r = uh_out_burst(u->key, g_dev.addr, ep, mps, u->buf, u->len, want_zlp, &done, &zlp, &toggle,
                             progress);
        uh_unlock();
        u->done = done;
        u->zlp_sent = zlp;
        g_dev.toggle_out[ep] = toggle;
        if (r == UH_NAK) {
            return 0;
        }
        u->status = r == UH_OK ? 0 : errno_of(r);
        return 1;
    }
    // IN
    int mps = g_dev.mps_in[ep] ? g_dev.mps_in[ep] : 64;
    // As a burst: packets back to back under one bus lock while the device returns full packets
    // and the time budget lasts (interrupt endpoints - one packet per interval).
    bool burst = g_dev.type_in[ep] == 2 && g_burst_us > 0;
    int64_t tb = esp_timer_get_time();
    uh_lock();
    int res;
    for (;;) {
        bool p = false;
        res = in_one(u, ep, mps, &p);
        *progress |= p;
        if (res != 0 || !p || !burst || esp_timer_get_time() - tb >= g_burst_us) {
            break;
        }
    }
    uh_unlock();
    return res;
}

// One IN packet for a URB (under uh_lock). 1 - URB completed, 0 - not yet.
// IN stream diagnostics: packet did not fit into the rest of the URB, empty packets, dropped duplicates.
static uint32_t s_in_trunc, s_in_trunc_bytes, s_in_zlp, s_in_dup;
static int s_in_trunc_last_l, s_in_trunc_last_room, s_in_trunc_last_ep;

// Carry-over of the part of an IN packet that did not fit into the URB into the next URB of that endpoint.
// HPLIP reads the MLC header (6 bytes) from the scanner, then the data. On a regular host the request reaches
// the device immediately, while its buffer holds only the header. Here the request travels over Wi-Fi longer,
// the device manages to append the start of the data to the same packet - and the packet tail was lost,
// breaking the MLC stream. Now the tail is returned at the start of the next URB, so the client gets
// exactly the byte stream the device sent.
static uint8_t s_carry[16][64];
static uint8_t s_carry_len[16], s_carry_off[16];
static bool s_carry_short[16];   // the original packet was short: the transfer ends with it
static uint32_t s_in_carried;

static void carry_clear(int ep)
{
    if (ep < 0) {
        memset(s_carry_len, 0, sizeof(s_carry_len));
    } else {
        s_carry_len[ep & 0xF] = 0;
    }
}

static int in_one(urb_t *u, int ep, int mps, bool *progress)
{
    if (s_carry_len[ep]) {
        int room = u->len - u->done;
        int c = s_carry_len[ep] < room ? s_carry_len[ep] : room;
        memcpy(u->buf + u->done, s_carry[ep] + s_carry_off[ep], c);
        u->done += c;
        s_carry_off[ep] += c;
        s_carry_len[ep] -= c;
        s_in_carried += c;
        *progress = true;
        // carry left over (URB too small again), packet was short or URB is full - URB is done
        if (s_carry_len[ep] || s_carry_short[ep] || u->done >= u->len) {
            u->status = 0;
            return 1;
        }
        return 0; // the packet was full - the transfer continues with the next packets
    }
    uint8_t tmp[64];
    int l = 0;
    uint8_t pid;
    int64_t tp = esp_timer_get_time();
    int r = uh_in(g_dev.addr, ep, tmp, mps, &l, &pid);
    s_in_polls++;
    if (r == UH_OK) {
        // Gap between data packets, how many polls happened in between and how long from the
        // previous poll to the successful one (if large - we poll too rarely).
        int64_t gap = tp - s_in_last_data;
        int b = gap < 500 ? 0 : gap < 1000 ? 1 : gap < 2000 ? 2 : gap < 4000 ? 3 : 4;
        if (s_in_last_data) {
            s_in_gap_hist[b]++;
            s_in_polls_between += s_in_polls - 1;
            s_in_since_poll += tp - s_in_last_poll;
            s_in_data_n++;
        }
        s_in_last_data = tp;
        s_in_polls = 0;
    }
    s_in_last_poll = tp;
    if (r == UH_NAK) {
        return 0;
    }
    if (r == UH_LOST && (pid == PID_DATA1) == g_dev.toggle_in[ep]) {
        g_dev.toggle_in[ep] ^= 1; // the device considers the packet delivered
    }
    if (r != UH_OK) {
        u->status = errno_of(r);
        return 1;
    }
    *progress = true;
    if ((pid == PID_DATA1) != g_dev.toggle_in[ep]) {
        s_in_dup++;
        return 0; // retransmission of an already received packet
    }
    g_dev.toggle_in[ep] ^= 1;
    if (l == 0) {
        s_in_zlp++;
    }
    int c = l < u->len - u->done ? l : u->len - u->done;
    if (c < l) {
        s_in_trunc++;
        s_in_trunc_bytes += l - c;
        s_in_trunc_last_l = l;
        s_in_trunc_last_room = u->len - u->done;
        s_in_trunc_last_ep = ep;
        memcpy(s_carry[ep], tmp + c, l - c);
        s_carry_off[ep] = 0;
        s_carry_len[ep] = l - c;
        s_carry_short[ep] = l < mps;
    }
    memcpy(u->buf + u->done, tmp, c);
    u->done += c;
    if (l < mps || u->done >= u->len) {
        u->status = 0;
        return 1;
    }
    return 0;
}

static void send_ret_unlink(uint32_t seq, int status)
{
    uint8_t r[48] = { 0 };
    put32(r, RET_UNLINK);
    put32(r + 4, seq);
    put32(r + 20, (uint32_t)status);
    out_put(r, 48);
}

// All replies to the client go through one queue in strict order. This matters: if RET_UNLINK
// overtakes RET_SUBMIT of the same URB, vhci_hcd gets a reply for an already given-back URB and drops the connection.
static void enqueue_ret(urb_t *u, bool submit, bool unlink, uint32_t unlink_seq, int unlink_status)
{
    ret_item_t it = { .u = u, .submit = submit, .unlink = unlink, .unlink_seq = unlink_seq,
                      .unlink_status = unlink_status };
    xQueueSend(s_retq, &it, portMAX_DELAY);
}

static void sender_task(void *arg)
{
    for (;;) {
        ret_item_t it;
        xQueueReceive(s_retq, &it, portMAX_DELAY);
        // Wait ~1 ms and take everything accumulated: otherwise each URB (128 bytes) wakes the network stack
        // separately, and the worker task polling the bus keeps getting preempted.
        if (g_ret_batch_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(g_ret_batch_ms));
        }
        // take everything already accumulated and send it in one piece
        do {
            if (it.submit) {
                send_ret_submit(it.u, it.u->status);
            }
            if (it.unlink) {
                send_ret_unlink(it.unlink_seq, it.unlink_status);
            }
            if (it.u) {
                urb_free(it.u);
            }
        } while (s_out_len < 3072 && xQueueReceive(s_retq, &it, 0) == pdTRUE);
        out_flush();
    }
}

static void worker_task(void *arg)
{
    int64_t last_progress = 0, last_yield = 0;
    for (;;) {
        if (s_flush) {
            // Only the worker task clears the queue - so a URB is never freed from under its hands.
            xSemaphoreTake(s_qlock, portMAX_DELAY);
            while (s_q) {
                urb_t *u = s_q;
                s_q = u->next;
                urb_free(u);
            }
            s_cur = NULL;
            s_flush = false;
            xSemaphoreGive(s_qlock);
        }
        // Share of time with no bulk IN URB in the queue: the client has not sent a new one yet
        // (network latency) - then the device waits for us no matter how fast we poll.
        {
            int64_t now = esp_timer_get_time();
            if (s_prev_iter) {
                s_in_present[s_prev_has_in] += now - s_prev_iter;
            }
            s_prev_iter = now;
            bool has = false;
            xSemaphoreTake(s_qlock, portMAX_DELAY);
            for (urb_t *v = s_q; v; v = v->next) {
                if (v->dir && g_dev.type_in[v->ep & 0xF] == 2) {
                    has = true;
                    break;
                }
            }
            xSemaphoreGive(s_qlock);
            s_prev_has_in = has;
        }
        if (!s_q) {
            int64_t tw = esp_timer_get_time();
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
            s_wt[3] += esp_timer_get_time() - tw;
            continue;
        }
        int64_t tpass = esp_timer_get_time();
        trace_ev(TR_PASS, 0);
        bool progress = false;
        // One URB per endpoint (order within an endpoint is preserved).
        // s_cur is the URB in progress: UNLINK does not touch it (it completes with a normal RET_SUBMIT).
        uint32_t seen = 0;
        xSemaphoreTake(s_qlock, portMAX_DELAY);
        urb_t *u = s_q;
        s_cur = u;
        xSemaphoreGive(s_qlock);
        while (u && !s_flush) {
            int e = u->ep & 0xF, d = u->dir ? 1 : 0;
            uint32_t key = 1u << (e + (d ? 16 : 0));
            bool skip = seen & key;
            seen |= key;
            // Endpoint schedule: interrupt - once per bInterval, after NAK - a pause (grows from 50 us to 1 ms).
            // Otherwise empty polls eat most of the bus time.
            int64_t t = esp_timer_get_time();
            if (e && t < s_ep_next[d][e]) {
                skip = true;
            }
            bool step_progress = false;
            int64_t ts0 = esp_timer_get_time();
            if (!skip) {
                trace_ev(TR_STEP_B, e | (d << 4));
            }
            bool done = !skip && urb_step(u, &step_progress);
            if (!skip) {
                trace_ev(TR_STEP_E, done);
            }
            s_wt[0] += esp_timer_get_time() - ts0;
            if (!skip && e) {
                uint8_t type = d ? g_dev.type_in[e] : g_dev.type_out[e];
                uint8_t iv = d ? g_dev.interval_in[e] : g_dev.interval_out[e];
                if (type == 3) {
                    s_ep_next[d][e] = t + (int64_t)(iv ? iv : 1) * 1000;
                } else if (step_progress) {
                    s_ep_backoff[d][e] = 0;
                    s_ep_next[d][e] = 0;
                } else {
                    int b = s_ep_backoff[d][e];
                    b = b ? (b * 2 > g_nak_backoff_max ? g_nak_backoff_max : b * 2) : 50;
                    s_ep_backoff[d][e] = b;
                    s_ep_next[d][e] = t + b;
                }
            }
            progress |= step_progress;
            xSemaphoreTake(s_qlock, portMAX_DELAY);
            urb_t *next = u->next;
            bool unlinked = u->unlinked;
            if (done || unlinked) {
                q_remove(u);
            }
            s_cur = next;
            xSemaphoreGive(s_qlock);
            // RETs are sent by a separate task: sending to TCP takes up to 10 ms, the bus must not wait.
            // URB was cancelled while we worked on it: if it completed - RET_SUBMIT and RET_UNLINK(0),
            // if not - only RET_UNLINK(-ECONNRESET), as the Linux kernel stub does.
            if (u->blk) {
                // chunk of a URB that has already been answered: the error is returned on the next OUT of the endpoint
                if (done) {
                    if (u->status && !s_ep_err[e]) {
                        s_ep_err[e] = u->status;
                        s_wb_errs++;
                    }
                    urb_free(u);
                }
            } else if (unlinked) {
                enqueue_ret(u, done, true, u->unlink_seq, done ? 0 : -E_CONNRESET);
            } else if (done) {
                enqueue_ret(u, true, false, 0, 0);
            }
            u = next;
        }
        // While data flows, NAK means "wait a few microseconds" - poll again right away, like a real host.
        // After 20 ms of silence sleep for a tick between passes. Every 10 ms a tick is yielded unconditionally,
        // otherwise the idle task starves during a long transfer and the watchdog fires.
        int64_t now = esp_timer_get_time();
        s_wt[4] += now - tpass; // the whole pass; URB steps are subtracted when printing
        if (progress) {
            last_progress = now;
        }
        if (now - last_yield > 10000) {
            last_yield = now;
            trace_ev(TR_DELAY, 10);
            vTaskDelay(1);
            trace_ev(TR_WAKE, 0);
            s_wt[1] += esp_timer_get_time() - now;
        } else if (!progress) {
            if (now - last_progress > 20000) {
                s_idle_sleeps++;
                last_yield = now;
                trace_ev(TR_DELAY, 20);
                vTaskDelay(1);
                trace_ev(TR_WAKE, 0);
                s_wt[1] += esp_timer_get_time() - now;
            } else {
                trace_ev(TR_YIELD, 0);
                taskYIELD();
                trace_ev(TR_WAKE, 1);
                s_wt[2] += esp_timer_get_time() - now;
            }
        }
    }
}

static void flush_queue(void)
{
    s_flush = true;
    xTaskNotifyGive(s_worker);
    while (s_flush) {
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

static int handle_op(int c)
{
    uint8_t h[8];
    if (recv_all(c, h, 8)) {
        return -1;
    }
    uint16_t code = get16(h + 2);
    if (code == OP_REQ_DEVLIST) {
        uint8_t r[8 + 4 + 312 + 4 * 16] = { 0 };
        put16(r, USBIP_VERSION);
        put16(r + 2, OP_REP_DEVLIST);
        int n = 12;
        if (g_dev.present) {
            put32(r + 8, 1);
            fill_udev(r + 12);
            n += 312;
            // interfaces
            int ni = 0;
            for (int i = 0; i + 2 <= g_dev.cfg_len && ni < 16;) {
                int l = g_dev.cfg_desc[i];
                if (l < 2) {
                    break;
                }
                if (g_dev.cfg_desc[i + 1] == 4 && l >= 9) {
                    r[n] = g_dev.cfg_desc[i + 5];
                    r[n + 1] = g_dev.cfg_desc[i + 6];
                    r[n + 2] = g_dev.cfg_desc[i + 7];
                    n += 4;
                    ni++;
                }
                i += l;
            }
            r[12 + 311] = ni;
        }
        send_all(c, r, n);
        return 1; // the client closes the connection after the list
    }
    if (code == OP_REQ_IMPORT) {
        uint8_t busid[32];
        if (recv_all(c, busid, 32)) {
            return -1;
        }
        uint8_t r[8 + 312] = { 0 };
        put16(r, USBIP_VERSION);
        put16(r + 2, OP_REP_IMPORT);
        if (!g_dev.present) {
            uh_enumerate();
        }
        if (!g_dev.present || strncmp((char *)busid, "1-1", 32) != 0) {
            put32(r + 4, 1);
            send_all(c, r, 8);
            return 1;
        }
        fill_udev(r + 8);
        send_all(c, r, sizeof(r));
        ESP_LOGI(TAG, "device imported by client");
        return 0;
    }
    ESP_LOGW(TAG, "unknown operation %04x", code);
    return -1;
}

static void q_append(urb_t *u)
{
    xSemaphoreTake(s_qlock, portMAX_DELAY);
    urb_t **pp = &s_q;
    while (*pp) {
        pp = &(*pp)->next;
    }
    *pp = u;
    xSemaphoreGive(s_qlock);
    xTaskNotifyGive(s_worker);
}

static int drain(int c, int n)
{
    uint8_t junk[64];
    while (n > 0) {
        int k = n > 64 ? 64 : n;
        if (recv_all(c, junk, k)) {
            return -1;
        }
        n -= k;
    }
    return 0;
}

// Bulk OUT with early completion: data goes in WB_BLK chunks into pool blocks, each chunk is a separate URB
// with no reply (seqnum 0, UNLINK will not find it); the URB itself completes as soon as all data is received.
// -1 - connection lost.
static int wb_submit(int c, urb_t *u)
{
    int ep = u->ep & 0xF;
    __atomic_fetch_add(&g_urb_bytes, u->len, __ATOMIC_RELAXED); // as for a regular URB (urb_free subtracts it)
    int err = s_ep_err[ep];
    if (err) {
        // the previous URB on this endpoint did not reach the device - report it now
        s_ep_err[ep] = 0;
        if (drain(c, u->len)) {
            urb_free(u);
            return -1;
        }
        u->status = err;
        enqueue_ret(u, true, false, 0, 0);
        return 0;
    }
    s_wb_urbs++;
    int off = 0;
    while (off < u->len) {
        int n = u->len - off < WB_BLK ? u->len - off : WB_BLK;
        uint8_t bi;
        int64_t tw = esp_timer_get_time();
        // a free block appears once the device takes the previous data
        if (xQueueReceive(s_wb_free, &bi, pdMS_TO_TICKS(30000)) != pdTRUE) {
            ESP_LOGW(TAG, "device has not taken data for 30 s");
            if (drain(c, u->len - off)) {
                urb_free(u);
                return -1;
            }
            u->status = -E_TIMEDOUT;
            enqueue_ret(u, true, false, 0, 0);
            return 0;
        }
        s_wb_wait_us += esp_timer_get_time() - tw;
        urb_t *ch = calloc(1, sizeof(urb_t));
        if (!ch) {
            xQueueSend(s_wb_free, &bi, 0);
            s_nomem++;
            if (drain(c, u->len - off)) {
                urb_free(u);
                return -1;
            }
            u->status = -E_NOMEM;
            enqueue_ret(u, true, false, 0, 0);
            return 0;
        }
        __atomic_fetch_add(&g_urb_count, 1, __ATOMIC_RELAXED);
        __atomic_fetch_add(&g_urb_bytes, n, __ATOMIC_RELAXED);
        ch->blk = bi + 1;
        ch->buf = s_wb_pool[bi];
        ch->key = s_wb_key++ | 0x80000000;
        ch->dir = 0;
        ch->ep = u->ep;
        ch->len = n;
        ch->t_sub = esp_timer_get_time();
        // ZLP/short packet only at the end of the URB (chunks are multiples of the packet size)
        ch->flags = off + n == u->len ? u->flags : 0;
        if (recv_all(c, ch->buf, n)) {
            urb_free(ch);
            urb_free(u);
            return -1;
        }
        s_wb_chunks++;
        q_append(ch);
        off += n;
    }
    u->done = u->len;
    u->status = 0;
    enqueue_ret(u, true, false, 0, 0);
    return 0;
}

static int s_ls = -1;
static int s_pending = -1; // connection with IMPORT accepted inside urb_loop

// New connection during a session: a device list is answered right away, IMPORT replaces the current client.
static bool take_newcomer(void)
{
    int nc = accept(s_ls, NULL, NULL);
    if (nc < 0) {
        return false;
    }
    struct timeval tv = { .tv_sec = 2 };
    setsockopt(nc, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    uint8_t h[8];
    int n = recv(nc, h, sizeof(h), MSG_PEEK | MSG_WAITALL);
    tv.tv_sec = 0;
    setsockopt(nc, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    if (n == 8 && get16(h + 2) == OP_REQ_IMPORT) {
        s_pending = nc;
        return true;
    }
    if (n == 8) {
        handle_op(nc);
    }
    close(nc);
    return false;
}

static void urb_loop(int c)
{
    s_attached = true;
    for (;;) {
        // between commands wait on both the client and the listening socket: a new connection
        // replaces the old one immediately, without waiting for keepalive (the client may have vanished without FIN)
        fd_set rf;
        FD_ZERO(&rf);
        FD_SET(c, &rf);
        FD_SET(s_ls, &rf);
        if (select((c > s_ls ? c : s_ls) + 1, &rf, NULL, NULL, NULL) < 0) {
            break;
        }
        if (FD_ISSET(s_ls, &rf) && take_newcomer()) {
            ESP_LOGW(TAG, "new client imports the device, closing the old connection");
            break;
        }
        if (!FD_ISSET(c, &rf)) {
            continue;
        }
        uint8_t h[48];
        if (recv_all(c, h, 48)) {
            break;
        }
        uint32_t cmd = get32(h);
        uint32_t seq = get32(h + 4);
        if (cmd == CMD_SUBMIT) {
            s_cnt_submit++;
            urb_t *u = calloc(1, sizeof(urb_t));
            if (!u) {
                ESP_LOGE(TAG, "out of memory for URB");
                break;
            }
            __atomic_fetch_add(&g_urb_count, 1, __ATOMIC_RELAXED);
            u->seqnum = seq;
            u->t_sub = esp_timer_get_time();
            trace_ev(TR_SUBMIT, (u->ep & 0xF) | (u->dir << 4));
            u->dir = get32(h + 12);
            u->ep = get32(h + 16);
            u->flags = get32(h + 20);
            u->len = (int32_t)get32(h + 24);
            memcpy(u->setup, h + 40, 8);
            if (u->len < 0 || u->len > MAX_URB_BUF) {
                // OUT data must still be read out of the stream
                int skip = u->dir ? 0 : u->len;
                uint8_t junk[64];
                while (skip > 0) {
                    int n = skip > 64 ? 64 : skip;
                    if (recv_all(c, junk, n)) break;
                    skip -= n;
                }
                u->status = -E_NOMEM;
                enqueue_ret(u, true, false, 0, 0);
                continue;
            }
            u->key = seq;
            if (g_wb && !u->dir && u->len > 0 && (u->ep & 0xF) && g_dev.type_out[u->ep & 0xF] == 2) {
                int r = wb_submit(c, u);
                if (r < 0) {
                    break; // connection lost
                }
                continue;
            }
            if (!u->dir && u->len > 0) {
                // wait until the device takes what is already received (up to 10 s, then try anyway)
                int64_t tw = esp_timer_get_time();
                bool waited = false;
                while (s_out_inflight > 0 && s_out_inflight + u->len > OUT_INFLIGHT_MAX) {
                    if (esp_timer_get_time() - tw > 10000000) {
                        break;
                    }
                    waited = true;
                    vTaskDelay(pdMS_TO_TICKS(2));
                }
                if (waited) {
                    s_out_waits++;
                    s_out_wait_us += esp_timer_get_time() - tw;
                }
            }
            u->buf = malloc(u->len ? u->len : 1);
            __atomic_fetch_add(&g_urb_bytes, u->len > 0 ? u->len : 1, __ATOMIC_RELAXED);
            if (!u->buf) {
                // OUT data must still be read out of the stream, otherwise it gets out of sync
                s_nomem++;
                ESP_LOGW(TAG, "out of memory for a %ld-byte URB, free %u", (long)u->len,
                         (unsigned)esp_get_free_heap_size());
                int skip = u->dir ? 0 : u->len;
                uint8_t junk[64];
                bool lost = false;
                while (skip > 0) {
                    int n = skip > 64 ? 64 : skip;
                    if (recv_all(c, junk, n)) {
                        lost = true;
                        break;
                    }
                    skip -= n;
                }
                if (lost) {
                    urb_free(u);
                    break;
                }
                u->status = -E_NOMEM;
                enqueue_ret(u, true, false, 0, 0);
                continue;
            }
            if (!u->dir && u->len > 0) {
                u->out_held = true;
                __atomic_fetch_add(&s_out_inflight, u->len, __ATOMIC_RELAXED);
            }
            if (!u->dir && u->len && recv_all(c, u->buf, u->len)) {
                urb_free(u);
                break;
            }
            if (g_verbose > 1) {
                uh_printf("SUBMIT #%lu ep%lu %s len %ld\r\n", (unsigned long)seq, (unsigned long)u->ep,
                           u->dir ? "IN" : "OUT", (long)u->len);
            }
            xSemaphoreTake(s_qlock, portMAX_DELAY);
            urb_t **pp = &s_q;
            while (*pp) {
                pp = &(*pp)->next;
            }
            *pp = u;
            xSemaphoreGive(s_qlock);
            xTaskNotifyGive(s_worker);
        } else if (cmd == CMD_UNLINK) {
            s_cnt_unlink++;
            uint32_t target = get32(h + 20);
            bool found = false, deferred = false;
            urb_t *victim = NULL;
            xSemaphoreTake(s_qlock, portMAX_DELAY);
            for (urb_t *u = s_q; u; u = u->next) {
                if (u->seqnum == target) {
                    found = true;
                    if (u == s_cur) {
                        // the worker task is on it right now: it replies itself once it lets go
                        u->unlinked = true;
                        u->unlink_seq = seq;
                        deferred = true;
                    } else {
                        q_remove(u);
                        victim = u;
                    }
                    break;
                }
            }
            xSemaphoreGive(s_qlock);
            if (victim) {
                enqueue_ret(victim, false, true, seq, -E_CONNRESET);
            } else if (!found) {
                // already completed: RET_SUBMIT is earlier in the queue, this reply goes out after it
                enqueue_ret(NULL, false, true, seq, 0);
            }
            (void)deferred;
        } else {
            ESP_LOGW(TAG, "unknown command %lu", (unsigned long)cmd);
            break;
        }
    }
    s_attached = false;
}

static void server_task(void *arg)
{
    int ls = s_ls = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    int one = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(USBIP_PORT) };
    bind(ls, (struct sockaddr *)&a, sizeof(a));
    listen(ls, 2);
    ESP_LOGI(TAG, "USB/IP on tcp/%d", USBIP_PORT);
    for (;;) {
        int c = s_pending >= 0 ? s_pending : accept(ls, NULL, NULL);
        s_pending = -1;
        if (c < 0) {
            continue;
        }
        setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        // the client may vanish without FIN (WSL restart, PC sleep): without keepalive
        // urb_loop hangs in recv forever and new clients are never accepted
        int idle = 15, intvl = 5, cnt = 3;
        setsockopt(c, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
        setsockopt(c, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
        setsockopt(c, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl));
        setsockopt(c, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt));
        int r = handle_op(c);
        if (r == 0) {
            s_sock = c;
            urb_loop(c);
            xSemaphoreTake(s_txlock, portMAX_DELAY);
            s_sock = -1;
            xSemaphoreGive(s_txlock);
            flush_queue();
            memset((void *)s_ep_err, 0, sizeof(s_ep_err));
            carry_clear(-1);
            ESP_LOGI(TAG, "client disconnected");
        }
        close(c);
    }
}

static void cmd_usbip(int argc, char **argv)
{
    int n = 0;
    xSemaphoreTake(s_qlock, portMAX_DELAY);
    for (urb_t *u = s_q; u; u = u->next) {
        n++;
    }
    xSemaphoreGive(s_qlock);
    uh_printf("client %s, SUBMIT %lu, completed %lu, UNLINK %lu, queued %d\r\n",
               s_attached ? "attached" : "none", (unsigned long)s_cnt_submit, (unsigned long)s_cnt_done,
               (unsigned long)s_cnt_unlink, n);
    for (int d = 0; d < 2; d++) {
        if (s_lat_n[d]) {
            uh_printf("  %s: URB %lu, %llu bytes, SUBMIT->RET latency avg %lld us, max %lld us\r\n",
                       d ? "IN " : "OUT", (unsigned long)s_lat_n[d], (unsigned long long)s_bytes[d],
                       s_lat_sum[d] / s_lat_n[d], s_lat_max[d]);
        }
    }
    if (s_lat_n[1]) {
        uh_printf("  IN: queued at completion avg %lu URB, empty %lu times; worker idle sleeps %lu\r\n",
                   (unsigned long)(s_in_depth_sum / s_lat_n[1]), (unsigned long)s_in_starved,
                   (unsigned long)s_idle_sleeps);
    }
    if (s_cnt_done) {
        uh_printf("  sending RET to TCP: total %lld ms, max %lld us\r\n", s_send_sum / 1000, s_send_max);
    }
    uh_printf("  OUT queued %d bytes; waited for room %lu times (total %lld ms); out of memory for URB %lu times\r\n",
               s_out_inflight, (unsigned long)s_out_waits, s_out_wait_us / 1000, (unsigned long)s_nomem);
    uh_printf("  OUT write-behind (wb=%d): URB %lu, chunks %lu, waited for a block total %lld ms, deferred errors %lu\r\n",
               g_wb, (unsigned long)s_wb_urbs, (unsigned long)s_wb_chunks, s_wb_wait_us / 1000,
               (unsigned long)s_wb_errs);
    uh_printf("  IN stream: packet did not fit the URB %lu times (%lu bytes carried to the next URB, delivered %lu;"
               " last: ep%d packet %d, room %d), empty packets %lu, duplicates dropped %lu\r\n",
               (unsigned long)s_in_trunc, (unsigned long)s_in_trunc_bytes, (unsigned long)s_in_carried,
               s_in_trunc_last_ep, s_in_trunc_last_l, s_in_trunc_last_room, (unsigned long)s_in_zlp,
               (unsigned long)s_in_dup);
    if (s_in_data_n) {
        uh_printf("  IN gaps between data packets: <0.5ms %lu, <1 %lu, <2 %lu, <4 %lu, >=4 %lu; polls between them %llu.%llu,"
                   " previous poll to successful one %llu us\r\n",
                   (unsigned long)s_in_gap_hist[0], (unsigned long)s_in_gap_hist[1], (unsigned long)s_in_gap_hist[2],
                   (unsigned long)s_in_gap_hist[3], (unsigned long)s_in_gap_hist[4],
                   s_in_polls_between / s_in_data_n, s_in_polls_between * 10 / s_in_data_n % 10,
                   s_in_since_poll / s_in_data_n);
    }
    uh_printf("  worker task, ms: URB steps %lld, passes without steps %lld, vTaskDelay %lld, taskYIELD %lld, waiting for URB %lld\r\n",
               s_wt[0] / 1000, (s_wt[4] - s_wt[0]) / 1000, s_wt[1] / 1000, s_wt[2] / 1000, s_wt[3] / 1000);
    uh_printf("  bulk IN URB queued: none %lld ms, some %lld ms\r\n", s_in_present[0] / 1000, s_in_present[1] / 1000);
    if (argc > 1) {
        memset(s_in_present, 0, sizeof(s_in_present));
        memset(s_wt, 0, sizeof(s_wt));
        memset(s_in_gap_hist, 0, sizeof(s_in_gap_hist));
        s_in_data_n = 0;
        s_in_polls_between = s_in_since_poll = 0;
        s_send_sum = s_send_max = 0;
        memset(s_lat_sum, 0, sizeof(s_lat_sum));
        memset(s_lat_max, 0, sizeof(s_lat_max));
        memset(s_lat_n, 0, sizeof(s_lat_n));
        memset(s_bytes, 0, sizeof(s_bytes));
        s_in_depth_sum = s_in_starved = s_idle_sleeps = 0;
    }
}

void usbip_start(void)
{
    s_qlock = xSemaphoreCreateMutex();
    s_txlock = xSemaphoreCreateMutex();
    s_retq = xQueueCreate(64, sizeof(ret_item_t));
    // The sender has higher priority than the worker task: the worker polls the bus without sleeping and would never yield the CPU.
    s_wb_free = xQueueCreate(WB_NBLK, 1);
    for (uint8_t i = 0; i < WB_NBLK; i++) {
        xQueueSend(s_wb_free, &i, 0);
    }
    xTaskCreate(sender_task, "urbret", 4096, NULL, 11, NULL);
    xTaskCreate(worker_task, "urb", 6144, NULL, 10, &s_worker);
    // SUBMIT reception is above the worker task: the worker polls the bus without sleeping, the network would starve.
    xTaskCreate(server_task, "usbip", 6144, NULL, 12, NULL);
    uh_cmd_register("usbip", "USB/IP status", cmd_usbip);
}
