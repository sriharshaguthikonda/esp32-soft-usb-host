#pragma once
// Physical layer: GPSPI2 in dual-line half-duplex mode at 80 MHz + GDMA.
// D+ = GPIO19 (FSPID/MOSI), D- = GPIO18 (FSPIQ/MISO) - the native USB connector of the C3.
// Transaction: DOUT phase (transmit, SPI drives the lines), immediately followed by DIN (lines released, capture).
// On the C3 the DOUT and DIN lengths come from a single register, so they are equal; the packet goes at the end
// of DOUT, preceded by idle J (which is the bus idle state anyway).
#include <stdint.h>
#include <stdbool.h>
#include "usb_line.h"

#define PHY_DP_GPIO 19
#define PHY_DM_GPIO 18

#define PHY_BUF_BYTES 2048 // 8192 clocks = 102 us = ~1220 USB bits: a 64-byte packet (~700 bits) and self-tests (up to 6000 clocks)
#define PHY_MAX_CLK (PHY_BUF_BYTES * 4)

void phy_init(void);
void phy_take_pins(void);     // take the pins from USB-Serial-JTAG and give them to SPI
void phy_release_pins(void);  // give the pins back to USB-Serial-JTAG (flashing/console over USB)
bool phy_pins_taken(void);
void phy_drive(line_t l);     // hold a line state in software (bus reset = SE0)
void phy_float(void);         // give the lines back to SPI
void phy_lines(int *dp, int *dm);
void phy_set_pulls(int dp_pull, int dm_pull); // -1 down, 0 none, 1 up (for self-tests)

uint8_t *phy_txbuf(void);
uint8_t *phy_rxbuf(void);

// DOUT tx_clk clocks from txbuf, then DIN rx_clk clocks into rxbuf.
// If both lengths are non-zero they must match (hardware limitation). 0 - success.
int phy_xfer(int tx_clk, int rx_clk);
// The same split in two and with caller-owned buffers: start, then wait. The CPU is free in between,
// but the bus (other phy_* calls) must not be touched. phy_wait returns the transaction result.
int phy_start(const uint8_t *tx, int tx_clk, uint8_t *rx, int rx_clk);
int phy_wait(void);

// Segmented transaction (SCT): segments run back to back with a hardware CONF gap between them.
typedef struct {
    const uint8_t *tx;
    int tx_clk;
    uint8_t *rx;
    int rx_clk;
} phy_seg_t;
int phy_xfer_sct(const phy_seg_t *segs, int nseg, int conf_bitlen);
int phy_sct_start(const phy_seg_t *segs, int nseg, int conf_bitlen); // completion - phy_wait()

extern uint32_t g_phy_last_raw; // dma_int_raw after the last transaction (diagnostics)
extern uint32_t g_phy_tx_underruns, g_phy_rx_overruns;
extern int64_t g_phy_max_stall, g_phy_max_wait;
extern int g_phy_prefill_us;    // delay between starting DMA and starting SPI
extern int g_phy_prep;          // length of the PREP phase before DOUT, SPI clocks
void phy_hard_reset(void);

// SPI divider for low-speed self-tests (0 = 80 MHz).
void phy_set_slow_clock(int hz);
