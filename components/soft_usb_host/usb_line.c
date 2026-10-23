#include "usb_line.h"

#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <stddef.h>
#include "uh_console.h"
#include "esp_attr.h"
#include "esp_cpu.h"

int g_line_map = 0;
int g_dp_inv = 0;
uint32_t g_dec_cycles[3]; // ub_decode_span profile: edges, byte assembly, bit count

uint8_t usb_crc5(uint32_t v, int nbits)
{
    uint8_t crc = 0x1F;
    for (int i = 0; i < nbits; i++) {
        int b = (v >> i) & 1;
        if ((crc & 1) ^ b) {
            crc = (crc >> 1) ^ 0x14;
        } else {
            crc >>= 1;
        }
    }
    return crc ^ 0x1F;
}

static uint16_t s_crc16_tab[256];

static void crc16_init(void)
{
    for (int i = 0; i < 256; i++) {
        uint16_t c = i;
        for (int j = 0; j < 8; j++) {
            c = (c & 1) ? (c >> 1) ^ 0xA001 : c >> 1;
        }
        s_crc16_tab[i] = c;
    }
}

uint16_t IRAM_ATTR usb_crc16(const uint8_t *d, int len)
{
    if (!s_crc16_tab[1]) {
        crc16_init();
    }
    uint16_t crc = 0xFFFF;
    for (int i = 0; i < len; i++) {
        crc = (crc >> 8) ^ s_crc16_tab[(crc ^ d[i]) & 0xFF];
    }
    return crc ^ 0xFFFF;
}

int usb_mk_token(uint8_t *out, uint8_t pid, uint8_t addr, uint8_t ep)
{
    uint32_t v = (addr & 0x7F) | ((ep & 0xF) << 7);
    v |= (uint32_t)usb_crc5(v, 11) << 11;
    out[0] = usb_pid_byte(pid);
    out[1] = v & 0xFF;
    out[2] = v >> 8;
    return 3;
}

int usb_mk_sof(uint8_t *out, uint16_t frame)
{
    uint32_t v = frame & 0x7FF;
    v |= (uint32_t)usb_crc5(v, 11) << 11;
    out[0] = usb_pid_byte(PID_SOF);
    out[1] = v & 0xFF;
    out[2] = v >> 8;
    return 3;
}

int usb_mk_data(uint8_t *out, uint8_t pid, const uint8_t *d, int len)
{
    out[0] = usb_pid_byte(pid);
    if (len) {
        memcpy(out + 1, d, len);
    }
    uint16_t crc = usb_crc16(d, len);
    out[1 + len] = crc & 0xFF;
    out[2 + len] = crc >> 8;
    return len + 3;
}

const char *usb_pid_name(uint8_t pid)
{
    switch (pid & 0xF) {
    case PID_OUT: return "OUT";
    case PID_IN: return "IN";
    case PID_SOF: return "SOF";
    case PID_SETUP: return "SETUP";
    case PID_DATA0: return "DATA0";
    case PID_DATA1: return "DATA1";
    case PID_ACK: return "ACK";
    case PID_NAK: return "NAK";
    case PID_STALL: return "STALL";
    default: return "?";
    }
}

/* ---------------- transmit ---------------- */

void ub_init(usb_bits_t *b)
{
    b->n = 0;
    b->level = LS_J;
}

static inline void ub_push(usb_bits_t *b, line_t l)
{
    if (b->n < UB_MAX_BITS) {
        b->s[b->n++] = l;
    }
}

void ub_idle(usb_bits_t *b, int nbits)
{
    for (int i = 0; i < nbits; i++) {
        ub_push(b, LS_J);
    }
    b->level = LS_J;
}

// NRZI: 0 - level toggles, 1 - level stays.
static inline void ub_nrzi(usb_bits_t *b, int bit)
{
    if (!bit) {
        b->level = (b->level == LS_J) ? LS_K : LS_J;
    }
    ub_push(b, b->level);
}

void IRAM_ATTR ub_packet(usb_bits_t *b, const uint8_t *bytes, int len)
{
    b->level = LS_J;
    // SYNC: 0000000 1 (KJKJKJKK)
    for (int i = 0; i < 7; i++) {
        ub_nrzi(b, 0);
    }
    ub_nrzi(b, 1);
    int ones = 1;
    for (int i = 0; i < len; i++) {
        for (int j = 0; j < 8; j++) {
            int bit = (bytes[i] >> j) & 1;
            ub_nrzi(b, bit);
            if (bit) {
                if (++ones == 6) {
                    ub_nrzi(b, 0); // bit stuffing
                    ones = 0;
                }
            } else {
                ones = 0;
            }
        }
    }
    ub_push(b, LS_SE0);
    ub_push(b, LS_SE0);
    ub_push(b, LS_J);
    b->level = LS_J;
}

static inline uint8_t line_pair(line_t l)
{
    int dp = (l == LS_J || l == LS_SE1) ^ g_dp_inv; // D+ output may be inverted in the GPIO matrix
    int dm = (l == LS_K || l == LS_SE1);
    return g_line_map ? (uint8_t)((dp << 1) | dm) : (uint8_t)((dm << 1) | dp);
}

uint8_t ub_fill_byte(line_t l)
{
    uint8_t p = line_pair(l);
    return (uint8_t)(p * 0x55);
}

// Three USB bits = exactly 20 clocks = 5 buffer bytes, so a group of three bits can be laid down from a table.
// The group index is three line states (J/K/SE0) in base 3, 27 variants.
static uint8_t s_tab[27][5];
static int s_tab_key = -1;
static const uint8_t s_tri[4] = { [LS_SE0] = 2, [LS_J] = 0, [LS_K] = 1, [LS_SE1] = 0 };

static void render_slow(const usb_bits_t *b, uint8_t *buf, int nclk, int start);

static void build_table(void)
{
    usb_bits_t t;
    static const line_t st[3] = { LS_J, LS_K, LS_SE0 };
    for (int c = 0; c < 27; c++) {
        t.n = 3;
        t.s[0] = st[c % 3];
        t.s[1] = st[(c / 3) % 3];
        t.s[2] = st[c / 9];
        render_slow(&t, s_tab[c], 20, 0);
    }
    s_tab_key = g_line_map | (g_dp_inv << 1);
}

void IRAM_ATTR ub_render_at(const usb_bits_t *b, uint8_t *buf, int nclk, int start)
{
    int n3 = (b->n + 2) / 3;
    if (start < 0 || (start & 3) || start + n3 * 20 > nclk + 3) {
        render_slow(b, buf, nclk, start);
        return;
    }
    if (s_tab_key != (g_line_map | (g_dp_inv << 1))) {
        build_table();
    }
    uint8_t *p = buf + start / 4;
    memset(buf, ub_fill_byte(LS_J), start / 4);
    for (int k = 0; k < n3 * 3; k += 3) {
        // the tail is padded with J (bus idle)
        int a = s_tri[b->s[k]];
        int c = k + 1 < b->n ? s_tri[b->s[k + 1]] : 0;
        int d = k + 2 < b->n ? s_tri[b->s[k + 2]] : 0;
        memcpy(p, s_tab[a + 3 * c + 9 * d], 5);
        p += 5;
    }
    int used = p - buf;
    int total = (nclk + 3) / 4;
    if (used < total) {
        memset(p, ub_fill_byte(LS_J), total - used);
    }
}

static void render_slow(const usb_bits_t *b, uint8_t *buf, int nclk, int start)
{
    memset(buf, ub_fill_byte(LS_J), (nclk + 3) / 4);
    for (int k = 0; k < b->n; k++) {
        line_t l = (line_t)b->s[k];
        if (l == LS_J) {
            continue;
        }
        uint8_t p = line_pair(l);
        int c0 = start + USB_BITS_TO_CLK(k);
        int c1 = start + USB_BITS_TO_CLK(k + 1);
        for (int c = c0; c < c1 && c < nclk; c++) {
            if (c < 0) {
                continue;
            }
            int sh = 6 - 2 * (c & 3);
            buf[c >> 2] = (uint8_t)((buf[c >> 2] & ~(3 << sh)) | (p << sh));
        }
    }
}

int ub_render(const usb_bits_t *b, uint8_t *buf, int nclk)
{
    // Packet at the end of the buffer; length rounded up to three bits (tail is J) so the start is byte-aligned.
    int start = nclk - (b->n + 2) / 3 * 20;
    ub_render_at(b, buf, nclk, start);
    return start;
}

/* ---------------- receive ---------------- */

// Short SE0/SE1 between J and K is the moment the lines switch (D+ and D- do not change simultaneously).
#define GLITCH_MAX 3
// SE0 longer than this is end of packet (EOP = 2 bits = 13 clocks, with margin).
#define EOP_MIN 7

// Line state for each of the 4 clocks of any buffer byte (depends on g_line_map).
static uint8_t s_st[256][4];
static int s_st_map = -1;

// D+ for the 4 clocks of a byte: bit i = clock i (on D+ a packet has exactly one edge per level change,
// without the short switching SE0/SE1 seen when comparing both lines).
static uint8_t s_dp[256];

static void build_state_table(void)
{
    for (int b = 0; b < 256; b++) {
        uint8_t byte = b;
        s_dp[b] = 0;
        for (int i = 0; i < 4; i++) {
            s_st[b][i] = ub_state(&byte, i);
            line_t l = (line_t)s_st[b][i];
            if (l == LS_J || l == LS_SE1) {
                s_dp[b] |= 1 << i;
            }
        }
    }
    s_st_map = g_line_map;
}

#define ST(c) ((line_t)s_st[buf[(c) >> 2]][(c) & 3])

static int IRAM_ATTR bits_to_packet(const uint8_t *bits, int nb, usb_rx_pkt_t *pkt)
{
    // SYNC: several zeros and a one. The start may have been lost - 3 zeros are enough.
    int i1 = 0;
    while (i1 < nb && i1 < 10 && bits[i1] == 0) {
        i1++;
    }
    if (i1 >= nb || bits[i1] != 1 || i1 < 3) {
        pkt->err = "bad SYNC";
        return pkt->status;
    }

    uint8_t *out = pkt->data; // collect all bytes here temporarily, shift later
    int ones = 1, nbit = 0;
    for (int i = i1 + 1; i < nb; i++) {
        if (ones == 6) {
            if (bits[i] != 0) {
                pkt->err = "bit stuffing error";
                return pkt->status;
            }
            ones = 0;
            continue;
        }
        int bit = bits[i];
        ones = bit ? ones + 1 : 0;
        if ((nbit & 7) == 0) {
            if ((nbit >> 3) >= (int)sizeof(pkt->data)) {
                pkt->err = "too long";
                return pkt->status;
            }
            out[nbit >> 3] = 0;
        }
        out[nbit >> 3] |= bit << (nbit & 7);
        nbit++;
    }
    pkt->nbits = nbit;
    int nbytes = nbit / 8;
    if (nbytes < 1) {
        pkt->err = "empty packet";
        return pkt->status;
    }
    uint8_t pidb = out[0];
    if ((pidb & 0xF) != ((~pidb >> 4) & 0xF)) {
        pkt->err = "corrupt PID";
        pkt->pid = pidb;
        return pkt->status;
    }
    pkt->pid = pidb & 0xF;
    if (pkt->pid == PID_DATA0 || pkt->pid == PID_DATA1) {
        if (nbytes < 3) {
            pkt->err = "short DATA";
            return pkt->status;
        }
        int plen = nbytes - 3;
        uint16_t crc = usb_crc16(out + 1, plen);
        uint16_t got = out[1 + plen] | (out[2 + plen] << 8);
        memmove(pkt->data, out + 1, plen);
        pkt->len = plen;
        if (crc != got) {
            pkt->err = "CRC16";
            return pkt->status;
        }
    } else {
        pkt->len = 0;
        if (nbytes != 1 && nbytes != 3) {
            pkt->err = "unexpected length";
            return pkt->status;
        }
    }
    pkt->status = 0;
    pkt->err = NULL;
    return 0;
}

int IRAM_ATTR ub_decode(const uint8_t *buf, int nclk, int from, usb_rx_pkt_t *pkt)
{
    static uint8_t bits[UB_MAX_BITS * 2];
    int nb = 0;
    if (s_st_map != g_line_map) {
        build_state_table();
    }

    memset(pkt, 0, offsetof(usb_rx_pkt_t, data));
    pkt->len = 0;
    pkt->status = -1;

    // A buffer byte = 4 clocks. Almost the whole buffer is bytes with all 4 clocks in one state:
    // skip those whole and parse clock by clock only at transitions. Otherwise decoding
    // a 64-byte packet (~4400 clocks) took up to a millisecond.
    uint8_t fill[4];
    for (int i = 0; i < 4; i++) {
        fill[i] = ub_fill_byte((line_t)i);
    }
    int c = from;
    while (c < nclk) {
        if (!(c & 3) && c + 4 <= nclk && buf[c >> 2] == fill[LS_J]) {
            c += 4;
            continue;
        }
        if (ST(c) == LS_K) {
            break;
        }
        c++;
    }
    if (c >= nclk) {
        pkt->err = "no response";
        return pkt->status;
    }
    pkt->sop_clk = c;

    // Sample in the middle of each bit. t is the start of the current bit in thirds of a clock (bit = 20 thirds).
    // At every level change the boundary is re-aligned to the actual edge, so device clock drift
    // does not accumulate. One read per bit instead of parsing every clock: random data
    // (many short runs) used to take up to 0.5 ms to decode.
    int t = c * 3;
    line_t prev = LS_J; // before SYNC the bus is in J
    int eop = -1;
    for (;;) {
        int mid = (t + 10) / 3;
        if (mid >= nclk) {
            break;
        }
        line_t s = ST(mid);
        if (s == LS_SE0) {
            int a = mid, b = mid;
            while (a > 0 && ST(a - 1) == LS_SE0) {
                a--;
            }
            while (b < nclk && ST(b) == LS_SE0) {
                b++;
            }
            if (b - a < EOP_MIN && b < nclk) {
                pkt->err = "short SE0";
                pkt->eop_clk = a;
                return pkt->status;
            }
            eop = a;
            pkt->end_clk = b;
            break;
        }
        if (s == LS_SE1) {
            pkt->err = "SE1 on the line";
            pkt->eop_clk = mid;
            return pkt->status;
        }
        if (s != prev) {
            // the edge is somewhere near the expected boundary: find the first clock of the new level
            int c0 = t / 3 - 3, c1 = t / 3 + 3;
            if (c0 < 0) {
                c0 = 0;
            }
            for (int x = c0; x <= c1 && x < nclk; x++) {
                if (ST(x) == s) {
                    t = x * 3;
                    break;
                }
            }
            bits[nb++] = 0;
        } else {
            bits[nb++] = 1;
        }
        prev = s;
        if (nb >= (int)sizeof(bits)) {
            break;
        }
        t += 20;
    }
    if (eop < 0) {
        pkt->err = "no EOP";
        return pkt->status;
    }
    pkt->eop_clk = eop;

    return bits_to_packet(bits, nb, pkt);
}

int IRAM_ATTR ub_peek(const uint8_t *buf, int nclk, ub_peek_t *pk)
{
    if (s_st_map != g_line_map) {
        build_state_table();
    }
    uint8_t fj = ub_fill_byte(LS_J), fse0 = ub_fill_byte(LS_SE0);
    int c = 0;
    while (c < nclk) {
        if (!(c & 3) && c + 4 <= nclk && buf[c >> 2] == fj) {
            c += 4;
            continue;
        }
        if (ST(c) == LS_K) {
            break;
        }
        c++;
    }
    if (c >= nclk) {
        return -1; // no response
    }
    pk->sop = c;

    // SYNC + PID by mid-bit sampling. Bit stuffing is impossible here: SYNC ends with a single one,
    // and no PID has more than four ones in a row.
    uint8_t bits[24];
    int nb = 0, t = c * 3;
    line_t prev = LS_J;
    while (nb < (int)sizeof(bits)) {
        int mid = (t + 10) / 3;
        if (mid >= nclk) {
            return -2;
        }
        line_t s = ST(mid);
        if (s == LS_SE0 || s == LS_SE1) {
            break;
        }
        if (s != prev) {
            int c0 = t / 3 - 3, c1 = t / 3 + 3;
            for (int x = c0 < 0 ? 0 : c0; x <= c1 && x < nclk; x++) {
                if (ST(x) == s) {
                    t = x * 3;
                    break;
                }
            }
            bits[nb++] = 0;
        } else {
            bits[nb++] = 1;
        }
        prev = s;
        t += 20;
    }
    int i1 = 0;
    while (i1 < nb && bits[i1] == 0) {
        i1++;
    }
    if (i1 < 3 || i1 + 9 > nb) {
        return -3; // bad SYNC or no PID
    }
    uint8_t pid = 0;
    for (int i = 0; i < 8; i++) {
        pid |= bits[i1 + 1 + i] << i;
    }
    if ((pid & 0xF) != ((~pid >> 4) & 0xF)) {
        return -4;
    }
    pk->pid = pid & 0xF;

    // End of packet: EOP = SE0 of at least 13 clocks, so at least one whole buffer byte is SE0.
    // Single-clock SE0 glitches on line switching never fill a whole byte.
    for (int b = (c >> 2) + 1; b < (nclk >> 2); b++) {
        if (buf[b] == fse0) {
            int e = b * 4, f = b * 4 + 4;
            while (e > c && ST(e - 1) == LS_SE0) {
                e--;
            }
            while (f < nclk && ST(f) == LS_SE0) {
                f++;
            }
            pk->eop = e;
            pk->end = f;
            return 0;
        }
    }
    return -5; // the packet did not end within the window
}

// Index of the lowest set bit of a byte (not used for 0). The C3 has no ctz instruction.
static const uint8_t s_ctz8[256] = {
#define C4(x) x, 0, 1, 0, 2, 0, 1, 0, 3, 0, 1, 0, 2, 0, 1, 0
    C4(0), C4(4), C4(5), C4(4), C4(6), C4(4), C4(5), C4(4),
    C4(7), C4(4), C4(5), C4(4), C4(6), C4(4), C4(5), C4(4),
#undef C4
};

static inline int ctz32(uint32_t x)
{
    if (x & 0xFF) return s_ctz8[x & 0xFF];
    if (x & 0xFF00) return 8 + s_ctz8[(x >> 8) & 0xFF];
    if (x & 0xFF0000) return 16 + s_ctz8[(x >> 16) & 0xFF];
    return 24 + s_ctz8[x >> 24];
}

int IRAM_ATTR ub_decode_span(const uint8_t *buf, const ub_peek_t *pk, usb_rx_pkt_t *pkt)
{
    static uint8_t raw[1100]; // PID + data + CRC
    if (s_st_map != g_line_map) {
        build_state_table();
    }
    uint32_t cy0 = esp_cpu_get_cycle_count();
    memset(pkt, 0, offsetof(usb_rx_pkt_t, data));
    pkt->status = -1;
    pkt->sop_clk = pk->sop;
    pkt->eop_clk = pk->eop;
    pkt->end_clk = pk->end;

    // A run of n bits in NRZI is a "0" followed by n-1 "1"s. Bits go into a shift register in bulk,
    // unstuffing happens right here: after six ones in a row the next zero is stuffed and skipped.
    // The first 8 bits are SYNC (00000001), dropped via skip.
    uint32_t acc = 0;
    int accn = 0, ones = 0, nbytes = 0, skip = 8;
    bool stuffed = false;
    const char *err = NULL;
#define PUT_RUN(len) do {                                                                        \
        int _n = ((len) * 3 + 10) / 20; if (_n < 1) _n = 1;                                          \
        /* leading zero of the run */                                                                \
        if (stuffed) { stuffed = false; } else if (skip) { skip--; } else { accn++; }               \
        ones = 0;                                                                                    \
        int _k = _n - 1; /* ones */                                                                  \
        if (skip) { int _s = _k < skip ? _k : skip; skip -= _s; _k -= _s; ones = _n - 1 - _k; }      \
        if (_k) {                                                                                    \
            acc |= ((1u << _k) - 1) << accn; accn += _k; ones += _k;                                 \
            if (ones > 6) { err = "bit stuffing error"; goto fail; }                                 \
            if (ones == 6) { stuffed = true; ones = 0; }                                             \
        }                                                                                            \
        while (accn >= 8) {                                                                          \
            if (nbytes >= (int)sizeof(raw)) { err = "too long"; goto fail; }                         \
            raw[nbytes++] = acc & 0xFF; acc >>= 8; accn -= 8;                                       \
        }                                                                                            \
    } while (0)

    int run_start = pk->sop, eop = pk->eop;
    int b = pk->sop >> 2;
    uint32_t prevbit = 0; // D+ before SOP: bus in J... but the first SOP clock is already K - drop the edge at SOP
    for (int base = b * 4; base < eop; base += 32, b += 8) {
        uint32_t w = 0;
        for (int i = 0; i < 8; i++) {
            w |= (uint32_t)s_dp[buf[b + i]] << (4 * i);
        }
        uint32_t edges = w ^ ((w << 1) | prevbit);
        prevbit = w >> 31;
        int lo = pk->sop + 1 - base, hi = eop - base;
        if (lo > 0) {
            edges &= lo >= 32 ? 0 : ~((1u << lo) - 1);
        }
        if (hi < 32) {
            edges &= hi <= 0 ? 0 : ((1u << hi) - 1);
        }
        while (edges) {
            int i = ctz32(edges);
            edges &= edges - 1;
            PUT_RUN(base + i - run_start);
            run_start = base + i;
        }
    }
    PUT_RUN(eop - run_start);
#undef PUT_RUN
    g_dec_cycles[0] = esp_cpu_get_cycle_count() - cy0;
    g_dec_cycles[2] = nbytes * 8 + accn;

    if (nbytes < 1) {
        err = "empty packet";
        goto fail;
    }
    uint8_t pidb = raw[0];
    if ((pidb & 0xF) != ((~pidb >> 4) & 0xF)) {
        pkt->pid = pidb;
        err = "corrupt PID";
        goto fail;
    }
    pkt->pid = pidb & 0xF;
    if (pkt->pid == PID_DATA0 || pkt->pid == PID_DATA1) {
        if (nbytes < 3) {
            err = "short DATA";
            goto fail;
        }
        int plen = nbytes - 3;
        uint16_t got = raw[1 + plen] | (raw[2 + plen] << 8);
        if (usb_crc16(raw + 1, plen) != got) {
            err = "CRC16";
            goto fail;
        }
        memcpy(pkt->data, raw + 1, plen);
        pkt->len = plen;
    }
    g_dec_cycles[1] = esp_cpu_get_cycle_count() - cy0 - g_dec_cycles[0];
    pkt->status = 0;
    pkt->err = NULL;
    return 0;
fail:
    pkt->err = err;
    return pkt->status;
}

void ub_dump_runs(const uint8_t *buf, int nclk, int from, int max_runs)
{
    static const char *nm[] = { "0", "J", "K", "1" };
    char line[100];
    int o = 0, runs = 0;
    int c = from;
    o += snprintf(line + o, sizeof(line) - o, "  @%d:", from);
    while (c < nclk && runs < max_runs) {
        line_t s = ub_state(buf, c);
        int m = 0;
        while (c + m < nclk && ub_state(buf, c + m) == s) {
            m++;
        }
        o += snprintf(line + o, sizeof(line) - o, " %s%d", nm[s], m);
        if (o > 80) {
            uh_printf("%s\r\n", line);
            o = 0;
            line[0] = 0;
        }
        c += m;
        runs++;
    }
    if (o) {
        uh_printf("%s\r\n", line);
    }
}

/* ---------------- fast OUT transaction encoder ----------------
 * Same result as ub_packet + ub_idle + ub_render (checked by ub_render_out_check at startup),
 * but without a per-bit loop: bit stuffing per byte via run-of-ones tables, NRZI 32 bits at a time
 * (prefix XOR), rendering three bits at a time from two masks (K and SE0) through the same s_tab table.
 * Needed because preparing an OUT packet (~80 us per 32 bytes) became the printing bottleneck. */

#define FB_WORDS 28 // up to 896 bits: token + gap + 64-byte packet with worst-case stuffing, plus margin
typedef struct {
    uint32_t k[FB_WORDS + 1]; // 1 - K
    uint32_t s[FB_WORDS + 1]; // 1 - SE0 (otherwise J/K per mask k)
    int n;
} fastbits_t;

static uint8_t s_lead1[256], s_trail1[256], s_maxrun[256];
static uint8_t s_code3[64]; // [k3 | s3 << 3] -> s_tab index (J=0, K=1, SE0=2 in base 3)
static bool s_fast_ready;

static void fast_init(void)
{
    for (int b = 0; b < 256; b++) {
        int lead = 0, trail = 0, run = 0, maxrun = 0;
        while (lead < 8 && (b >> lead) & 1) {
            lead++;
        }
        while (trail < 8 && (b >> (7 - trail)) & 1) {
            trail++;
        }
        for (int j = 0; j < 8; j++) {
            run = (b >> j) & 1 ? run + 1 : 0;
            maxrun = run > maxrun ? run : maxrun;
        }
        s_lead1[b] = lead;
        s_trail1[b] = trail;
        s_maxrun[b] = maxrun;
    }
    for (int k3 = 0; k3 < 8; k3++) {
        for (int s3 = 0; s3 < 8; s3++) {
            int idx = 0, mul = 1;
            for (int j = 0; j < 3; j++) {
                int code = (s3 >> j) & 1 ? 2 : ((k3 >> j) & 1);
                idx += code * mul;
                mul *= 3;
            }
            s_code3[k3 | (s3 << 3)] = idx;
        }
    }
    s_fast_ready = true;
}

static inline void IRAM_ATTR put_bits(uint32_t *d, int m, uint32_t v, int n)
{
    int sh = m & 31;
    d[m >> 5] |= v << sh;
    if (sh + n > 32) {
        d[(m >> 5) + 1] |= v >> (32 - sh);
    }
}

// Packet (SYNC + bytes + EOP) into the masks starting at bit f->n.
static void IRAM_ATTR fb_packet(fastbits_t *f, const uint8_t *bytes, int len)
{
    uint32_t d[FB_WORDS + 1];
    memset(d, 0, sizeof(d));
    // SYNC: seven zeros and a one
    d[0] = 1u << 7;
    int m = 8, ones = 1;
    for (int i = 0; i < len; i++) {
        uint8_t b = bytes[i];
        if (ones + s_lead1[b] < 6 && s_maxrun[b] < 6) {
            put_bits(d, m, b, 8);
            m += 8;
            ones = s_trail1[b];
        } else {
            for (int j = 0; j < 8; j++) {
                int bit = (b >> j) & 1;
                if (bit) {
                    put_bits(d, m, 1, 1);
                }
                m++;
                if (bit) {
                    if (++ones == 6) {
                        m++; // stuffed zero
                        ones = 0;
                    }
                } else {
                    ones = 0;
                }
            }
        }
    }
    // NRZI: level is K where the number of zeros (level changes) since the packet start is odd
    int nw = (m + 31) >> 5;
    uint32_t carry = 0;
    int o = f->n;
    for (int w = 0; w < nw; w++) {
        uint32_t x = ~d[w];
        x ^= x << 1;
        x ^= x << 2;
        x ^= x << 4;
        x ^= x << 8;
        x ^= x << 16;
        x ^= carry;
        carry = (x & 0x80000000u) ? 0xFFFFFFFFu : 0;
        int cnt = m - w * 32 < 32 ? m - w * 32 : 32;
        if (cnt < 32) {
            x &= (1u << cnt) - 1;
        }
        put_bits(f->k, o + w * 32, x, cnt);
    }
    o += m;
    // EOP: SE0, SE0, J
    put_bits(f->s, o, 3, 2);
    f->n = o + 3;
}

int IRAM_ATTR ub_render_out(uint8_t *buf, int cap, uint8_t tok_pid, uint8_t addr, uint8_t ep, uint8_t data_pid,
                            const uint8_t *data, int len, int min_clk)
{
    if (len > 64) {
        return -1;
    }
    if (!s_fast_ready) {
        fast_init();
    }
    if (s_tab_key != (g_line_map | (g_dp_inv << 1))) {
        build_table();
    }
    fastbits_t f;
    memset(&f, 0, sizeof(f));
    uint8_t t[3], pk[67];
    usb_mk_token(t, tok_pid, addr, ep);
    fb_packet(&f, t, 3);
    f.n += 4; // J gap between token and data
    int npk = usb_mk_data(pk, data_pid, data, len);
    fb_packet(&f, pk, npk);

    int txc = USB_TX_CLK(f.n);
    int clk = txc > min_clk ? txc : min_clk;
    clk = (clk + 3) & ~3;
    int total = (clk + 3) / 4;
    if (total > cap) {
        return -1;
    }
    int n3 = (f.n + 2) / 3;
    int start = clk - n3 * 20;
    uint8_t fj = ub_fill_byte(LS_J);
    memset(buf, fj, start / 4);
    uint8_t *p = buf + start / 4;
    for (int i = 0; i < n3 * 3; i += 3) {
        int w = i >> 5, sh = i & 31;
        uint32_t k3 = f.k[w] >> sh, s3 = f.s[w] >> sh;
        if (sh > 29) {
            k3 |= f.k[w + 1] << (32 - sh);
            s3 |= f.s[w + 1] << (32 - sh);
        }
        memcpy(p, s_tab[s_code3[(k3 & 7) | ((s3 & 7) << 3)]], 5);
        p += 5;
    }
    int used = p - buf;
    if (used < total) {
        memset(p, fj, total - used);
    }
    return clk;
}

// Cross-checks the fast encoder against the regular one on random packets. 0 - identical, else first mismatch.
int ub_render_out_check(void)
{
    uint8_t *a = malloc(1536), *b = malloc(1536);
    usb_bits_t *bits = malloc(sizeof(usb_bits_t));
    int bad = 0;
    if (!a || !b || !bits) {
        bad = -1;
        goto out;
    }
    uint32_t seed = 12345;
    for (int it = 0; it < 400 && !bad; it++) {
        uint8_t d[64];
        int len = it < 65 ? it : (seed >> 8) % 65;
        for (int i = 0; i < len; i++) {
            seed = seed * 1103515245 + 12345;
            // some iterations are all ones or all zeros, to test stuffing across byte boundaries
            d[i] = it % 5 == 1 ? 0xFF : it % 5 == 2 ? 0x00 : (uint8_t)(seed >> 16);
        }
        uint8_t addr = (it * 7) & 0x7F, ep = it & 0xF, dpid = it & 1 ? PID_DATA1 : PID_DATA0;
        int min_clk = USB_BITS_TO_CLK(48);
        // regular path (as slot_prepare used to do it)
        uint8_t t[3], pk[67];
        usb_mk_token(t, PID_OUT, addr, ep);
        ub_init(bits);
        ub_packet(bits, t, 3);
        ub_idle(bits, 4);
        int n = usb_mk_data(pk, dpid, d, len);
        ub_packet(bits, pk, n);
        int txc = USB_TX_CLK(bits->n);
        int clk = (txc > min_clk ? txc : min_clk);
        clk = (clk + 3) & ~3;
        ub_render(bits, a, clk);
        int clk2 = ub_render_out(b, 1536, PID_OUT, addr, ep, dpid, d, len, min_clk);
        if (clk2 != clk || memcmp(a, b, (clk + 3) / 4) != 0) {
            bad = it + 1;
        }
    }
out:
    free(a);
    free(b);
    free(bits);
    return bad;
}
