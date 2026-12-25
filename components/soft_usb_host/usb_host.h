#pragma once
#include <stdint.h>
#include <stdbool.h>

// Transaction/transfer result codes
#define UH_OK       0
#define UH_NAK      (-1)   // device busy, retry later
#define UH_STALL    (-2)
#define UH_EIO      (-3)   // no response / corrupted packet
#define UH_TIMEOUT  (-4)
#define UH_EPROTO   (-5)
#define UH_NODEV    (-6)
#define UH_LOST     (-7)   // IN: device got the ACK but the data was corrupted - flip toggle, the packet is lost

typedef struct {
    bool present;
    bool configured;
    uint8_t addr;
    uint8_t mps0;
    uint8_t dev_desc[18];
    uint8_t cfg_desc[512];
    int cfg_len;
    uint8_t toggle_in[16];
    uint8_t toggle_out[16];
    uint16_t mps_in[16];
    uint16_t mps_out[16];
    uint8_t type_in[16];  // 2 - bulk, 3 - interrupt
    uint8_t type_out[16];
    uint8_t interval_in[16];  // bInterval (ms) for interrupt endpoints
    uint8_t interval_out[16];
} uh_device_t;

extern uh_device_t g_dev;

// Tunable parameters (the "set" command)
extern int g_verbose;
extern int g_ack_margin;   // SPI clocks between the end of the device packet and the start of the SCT gap
extern int g_sct_gap;      // conf_bitlen for SCT (APB clocks)
extern int g_nak_backoff_max; // max pause after NAK, us
extern int g_ret_batch_ms;
extern int g_wb;           // bulk OUT: early completion, data in pool chunks (usbip.c)
extern int g_burst_us;     // how long to hold the bus for one endpoint at a time, us (0 - one packet)

void uh_init(void);
void selftest_init(void); // "st" command: PHY and codec self-tests
void trace_init(void);    // "trace" command: timed event trace
void uh_lock(void);
void uh_unlock(void);
void uh_stop_sof(void); // stop bus traffic before a diagnostic firmware update

// Transactions (call with uh_lock held).
int uh_setup(uint8_t addr, const uint8_t setup[8]);
int uh_out(uint8_t addr, uint8_t ep, int toggle, const uint8_t *data, int len);
// Returns UH_OK and *pid (DATA0/DATA1), or NAK/STALL/EIO.
int uh_in(uint8_t addr, uint8_t ep, uint8_t *buf, int maxlen, int *len, uint8_t *pid);
// Burst of OUT packets of one URB (with uh_lock held): UH_OK - URB sent, UH_NAK - not ready/budget used up.
int uh_out_burst(uint32_t key, uint8_t addr, uint8_t ep, int mps, const uint8_t *buf, int len, bool want_zlp,
                 int *done, bool *zlp_sent, int *toggle, bool *progress);
void uh_out_invalidate(void);

// Whole transfers (they take the lock per transaction themselves so that SOFs keep going).
int uh_control(uint8_t addr, const uint8_t setup[8], uint8_t *data, int *actual, int timeout_ms);
int uh_bulk_out(uint8_t ep, const uint8_t *data, int len, int timeout_ms);
int uh_bulk_in(uint8_t ep, uint8_t *data, int maxlen, int *actual, int timeout_ms);

int uh_bus_reset(void);
int uh_enumerate(void);
void uh_parse_config(void);
const char *uh_err(int code);
