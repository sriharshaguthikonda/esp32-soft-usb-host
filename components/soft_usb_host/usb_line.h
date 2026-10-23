#pragma once
// USB Full Speed line layer: CRC, bit stuffing, NRZI, conversion to SPI samples and back.
//
// Samples: SPI in dual-line mode at 80 MHz, each clock carries a bit pair (D+, D-).
// One USB bit (12 Mbit/s) = 20/3 ≈ 6.67 clocks. Bit boundaries are floor(k*20/3), no accumulated error.
// A buffer byte holds 4 clocks, the most significant pair is the first clock.
#include <stdint.h>
#include <stdbool.h>

#define USB_CLK_NUM 20
#define USB_CLK_DEN 3
#define USB_BITS_TO_CLK(n) (((n) * USB_CLK_NUM) / USB_CLK_DEN)
#define USB_CLK_TO_BITS(c) (((c) * USB_CLK_DEN + USB_CLK_NUM / 2) / USB_CLK_NUM)
// Transmit length in clocks, rounded up to a multiple of three bits (see ub_render).
#define USB_TX_CLK(n) ((((n) + 2) / 3) * 20)

enum {
    PID_OUT = 0x1, PID_IN = 0x9, PID_SOF = 0x5, PID_SETUP = 0xD,
    PID_DATA0 = 0x3, PID_DATA1 = 0xB,
    PID_ACK = 0x2, PID_NAK = 0xA, PID_STALL = 0xE,
};

typedef enum { LS_SE0 = 0, LS_J = 1, LS_K = 2, LS_SE1 = 3 } line_t;

// Which bit of the pair in the SPI buffer is D+ (found by the self-test, command "map").
// 0: high bit of the pair = D-, low = D+;  1: high = D+, low = D-.
extern int g_line_map;
// 1: D+ output is inverted in the GPIO matrix. Then an SPI "zero" in the PREP phase drives D+ high (J)
// instead of an SE0 spike before every packet. Affects transmit only; receive is not inverted.
extern int g_dp_inv;

#define UB_MAX_BITS 1600
typedef struct {
    uint8_t s[UB_MAX_BITS]; // line_t for each bit interval
    int n;
    line_t level;
} usb_bits_t;

void ub_init(usb_bits_t *b);
void ub_idle(usb_bits_t *b, int nbits);
// Packet: SYNC + bytes (bytes[0] is the PID byte, CRC already included) + EOP.
void ub_packet(usb_bits_t *b, const uint8_t *bytes, int len);

uint8_t usb_crc5(uint32_t v, int nbits);
uint16_t usb_crc16(const uint8_t *d, int len);
static inline uint8_t usb_pid_byte(uint8_t pid) { return (pid & 0xF) | ((~pid & 0xF) << 4); }
int usb_mk_token(uint8_t *out, uint8_t pid, uint8_t addr, uint8_t ep);
int usb_mk_sof(uint8_t *out, uint16_t frame);
int usb_mk_data(uint8_t *out, uint8_t pid, const uint8_t *d, int len);

// Buffer byte filled with one line state for all 4 clocks.
uint8_t ub_fill_byte(line_t l);
// Place the bits at the end of an nclk-clock buffer (everything before is J). Returns the packet start clock.
int ub_render(const usb_bits_t *b, uint8_t *buf, int nclk);
// Draw the bits starting at clock start (for segments where the packet comes first).
void ub_render_at(const usb_bits_t *b, uint8_t *buf, int nclk, int start);

static inline line_t ub_state(const uint8_t *buf, int c)
{
    int v = (buf[c >> 2] >> (6 - 2 * (c & 3))) & 3;
    int dp, dm;
    if (g_line_map) {
        dp = v >> 1; dm = v & 1;
    } else {
        dp = v & 1; dm = v >> 1;
    }
    return dp ? (dm ? LS_SE1 : LS_J) : (dm ? LS_K : LS_SE0);
}

typedef struct {
    int status;          // 0 - ok, <0 - error (see err)
    const char *err;
    uint8_t pid;         // 4-bit PID
    uint8_t data[1100];  // for DATA: payload without CRC, otherwise empty
    int len;
    int sop_clk;         // clock of the first K of the sync pattern
    int eop_clk;         // clock where the end-of-packet SE0 starts
    int end_clk;         // clock where SE0 ended (bus back to J)
    int nbits;           // decoded bits after unstuffing (without sync)
} usb_rx_pkt_t;

// Looks for a packet starting at clock from. Returns pkt->status.
int ub_decode(const uint8_t *buf, int nclk, int from, usb_rx_pkt_t *pkt);

// Quick parse without data: PID and packet boundaries. Lets the ACK go out as early as possible,
// with the full CRC-checked decode done afterwards. 0 - success, <0 - no/broken response.
typedef struct {
    uint8_t pid;
    int sop, eop, end; // clocks: first K, SE0 start, SE0 end
} ub_peek_t;
int ub_peek(const uint8_t *buf, int nclk, ub_peek_t *pk);
// Full decode of a packet with known boundaries (after ub_peek): D+ only, several times faster.
int ub_decode_span(const uint8_t *buf, const ub_peek_t *pk, usb_rx_pkt_t *pkt);
// Debug: print runs of line states (like a logic analyzer).
void ub_dump_runs(const uint8_t *buf, int nclk, int from, int max_runs);
const char *usb_pid_name(uint8_t pid);

// Fast preparation of an OUT transaction (token + 4-bit gap + DATA) straight into the SPI buffer: same result
// as ub_packet/ub_idle/ub_render, several times faster. Data length up to 64. Returns clocks or -1.
int ub_render_out(uint8_t *buf, int cap, uint8_t tok_pid, uint8_t addr, uint8_t ep, uint8_t data_pid,
                  const uint8_t *data, int len, int min_clk);
// Cross-check against the regular encoder: 0 - identical.
int ub_render_out_check(void);
