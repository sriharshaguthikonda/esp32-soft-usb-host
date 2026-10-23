#include "usb_phy.h"

#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_attr.h"
#include "esp_rom_sys.h"
#include "driver/gpio.h"
#include "esp_rom_gpio.h"
#include "esp_private/gdma.h"
#include "esp_private/periph_ctrl.h"
#include "soc/gpio_sig_map.h"
#include "soc/spi_struct.h"
#include "soc/gpio_struct.h"
#include "hal/spi_ll.h"
#include "hal/gpio_ll.h"
#include "hal/usb_serial_jtag_ll.h"
#include "hal/dma_types.h"
#include "hal/gdma_ll.h"
#include "uh_console.h"

static const char *TAG = "phy";

#define HW (&GPSPI2)
#define MAX_DESC 8

static uint8_t s_tx[PHY_BUF_BYTES] __attribute__((aligned(4)));
static uint8_t s_rx[PHY_BUF_BYTES] __attribute__((aligned(4)));
static dma_descriptor_t s_txd[MAX_DESC * 2];
static dma_descriptor_t s_rxd[MAX_DESC];
static uint32_t s_conf[4][SOC_SPI_SCT_BUFFER_NUM_MAX] __attribute__((aligned(4)));

static gdma_channel_handle_t s_dtx, s_drx;
uint32_t g_phy_last_raw;
int64_t g_phy_max_stall, g_phy_max_wait; // diagnostics: longest gap between polls and longest wait for the hardware
int g_phy_prep = 4;       // PREP length in SPI clocks
int g_phy_prefill_us = 2; // delay after starting DMA so the TX FIFO has time to fill
static bool s_taken;

uint8_t *phy_txbuf(void) { return s_tx; }
uint8_t *phy_rxbuf(void) { return s_rx; }
bool phy_pins_taken(void) { return s_taken; }

// Link a buffer into a descriptor chain. Returns the number of descriptors used.
static int IRAM_ATTR link_desc(dma_descriptor_t *d, int maxd, void *buf, int len, bool rx)
{
    int n = 0;
    uint8_t *p = buf;
    while (len > 0 && n < maxd) {
        int chunk = len > 4092 ? 4092 : len;
        d[n].dw0.size = rx ? ((chunk + 3) & ~3) : chunk;
        d[n].dw0.length = rx ? 0 : chunk;
        d[n].dw0.suc_eof = 0;
        d[n].dw0.err_eof = 0;
        d[n].dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
        d[n].buffer = p;
        d[n].next = NULL;
        if (n > 0) {
            d[n - 1].next = &d[n];
        }
        p += chunk;
        len -= chunk;
        n++;
    }
    if (n > 0) {
        d[n - 1].dw0.suc_eof = 1;
    }
    return n;
}

static void base_config(void)
{
    spi_dev_t *hw = HW;
    spi_ll_master_init(hw);
    hw->clk_gate.clk_en = 1;
    hw->clk_gate.mst_clk_active = 1;
    hw->clk_gate.mst_clk_sel = 1; // APB 80 MHz
    hw->clock.val = 0;
    hw->clock.clk_equ_sysclk = 1;  // SPI_CLK = 80 MHz
    spi_ll_master_set_mode(hw, 0);
    hw->user.doutdin = 0;          // half duplex
    hw->user.sio = 0;
    hw->user.usr_command = 0;
    hw->user.usr_addr = 0;
    hw->user.usr_dummy = 0;
    // PREP before DOUT (like CS setup, but CS is not routed): without it the first byte may come from the stale FIFO.
    hw->user.cs_setup = 1;
    hw->user1.cs_setup_time = g_phy_prep - 1;
    hw->user.cs_hold = 0;
    spi_line_mode_t lm = { .cmd_lines = 1, .addr_lines = 1, .data_lines = 2 };
    spi_ll_master_set_line_mode(hw, lm);
    spi_ll_set_tx_lsbfirst(hw, false);
    spi_ll_set_rx_lsbfirst(hw, false);
    // Line levels outside the data phases: D+ (MOSI) = 1, D- (MISO) = 0, i.e. J.
    // Otherwise D- goes to 1 for ~1.5 us after every transaction and the bus shows SE1 (visible with "st map").
    spi_ll_set_mosi_free_level(hw, !g_dp_inv);
    hw->ctrl.q_pol = 0;
    hw->din_mode.val = 0;
    hw->din_num.val = 0;
    hw->dout_mode.val = 0;
    hw->misc.cs0_dis = 1;
    hw->misc.cs1_dis = 1;
    hw->misc.cs2_dis = 1;
    hw->misc.cs3_dis = 1;
    hw->misc.cs4_dis = 1;
    hw->misc.cs5_dis = 1;
    spi_ll_dma_set_rx_eof_generation(hw, false);
    spi_ll_disable_int(hw);
    spi_ll_conf_state_enable(hw, false);
    spi_ll_apply_config(hw);
}

void phy_set_slow_clock(int hz)
{
    spi_dev_t *hw = HW;
    if (hz <= 0) {
        hw->clock.val = 0;
        hw->clock.clk_equ_sysclk = 1;
    } else {
        spi_ll_master_set_clock(hw, 80000000, hz, 128);
    }
    spi_ll_apply_config(hw);
}

void phy_init(void)
{
    PERIPH_RCC_ATOMIC() {
        spi_ll_enable_bus_clock(SPI2_HOST, true);
        spi_ll_reset_register(SPI2_HOST);
    }
    base_config();

    gdma_channel_alloc_config_t tx_cfg = {
        .direction = GDMA_CHANNEL_DIRECTION_TX,
        .flags.reserve_sibling = 1,
    };
    ESP_ERROR_CHECK(gdma_new_ahb_channel(&tx_cfg, &s_dtx));
    gdma_channel_alloc_config_t rx_cfg = {
        .direction = GDMA_CHANNEL_DIRECTION_RX,
        .sibling_chan = s_dtx,
    };
    ESP_ERROR_CHECK(gdma_new_ahb_channel(&rx_cfg, &s_drx));
    gdma_connect(s_dtx, GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_SPI, 2));
    gdma_connect(s_drx, GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_SPI, 2));
    gdma_strategy_config_t st = { .owner_check = false, .auto_update_desc = false };
    gdma_apply_strategy(s_dtx, &st);
    gdma_apply_strategy(s_drx, &st);
    // Wi-Fi and other DMA users compete for the memory bus: SPI must be served first.
    gdma_set_priority(s_dtx, GDMA_LL_CHANNEL_MAX_PRIORITY);
    gdma_set_priority(s_drx, GDMA_LL_CHANNEL_MAX_PRIORITY);
    ESP_LOGI(TAG, "SPI2+GDMA ready, pins still belong to USB-Serial-JTAG");
}

static void route_spi(void)
{
    esp_rom_gpio_connect_out_signal(PHY_DP_GPIO, FSPID_OUT_IDX, g_dp_inv, false);
    esp_rom_gpio_connect_in_signal(PHY_DP_GPIO, FSPID_IN_IDX, false);
    esp_rom_gpio_connect_out_signal(PHY_DM_GPIO, FSPIQ_OUT_IDX, false, false);
    esp_rom_gpio_connect_in_signal(PHY_DM_GPIO, FSPIQ_IN_IDX, false);
    // Output enable is driven by SPI itself: it drives the lines in DOUT and releases them in DIN.
    gpio_ll_set_output_enable_ctrl(&GPIO, PHY_DP_GPIO, true, false);
    gpio_ll_set_output_enable_ctrl(&GPIO, PHY_DM_GPIO, true, false);
}

void phy_take_pins(void)
{
    if (s_taken) {
        return;
    }
    // Disable the built-in USB PHY and its 1.5k pull-up on D+ (otherwise we look like a "device").
    usb_serial_jtag_ll_phy_enable_pad(false);
    // Pulls on these pins are controlled by the USB PHY (pad_pull_override); regular gpio_pullup_en has no effect.
    // The host pulls both lines down.
    phy_set_pulls(-1, -1);

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PHY_DP_GPIO) | (1ULL << PHY_DM_GPIO),
        .mode = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en = 0,
        .pull_down_en = 0,
    };
    gpio_config(&io);
    gpio_ll_set_drive_capability(&GPIO, PHY_DP_GPIO, GPIO_DRIVE_CAP_2);
    gpio_ll_set_drive_capability(&GPIO, PHY_DM_GPIO, GPIO_DRIVE_CAP_2);
    route_spi();
    s_taken = true;
    uh_usb_console(false);
    ESP_LOGW(TAG, "D+/D- pins handed to the host (USB-JTAG disabled)");
}

void phy_release_pins(void)
{
    gpio_reset_pin(PHY_DP_GPIO);
    gpio_reset_pin(PHY_DM_GPIO);
    usb_serial_jtag_ll_phy_disable_pull_override();
    usb_serial_jtag_ll_phy_enable_pad(true);
    s_taken = false;
    uh_usb_console(true);
    ESP_LOGW(TAG, "pins returned to USB-Serial-JTAG");
}

void phy_drive(line_t l)
{
    int dp = (l == LS_J || l == LS_SE1);
    int dm = (l == LS_K || l == LS_SE1);
    gpio_set_level(PHY_DP_GPIO, dp);
    gpio_set_level(PHY_DM_GPIO, dm);
    esp_rom_gpio_connect_out_signal(PHY_DP_GPIO, SIG_GPIO_OUT_IDX, false, false);
    esp_rom_gpio_connect_out_signal(PHY_DM_GPIO, SIG_GPIO_OUT_IDX, false, false);
    gpio_ll_set_output_enable_ctrl(&GPIO, PHY_DP_GPIO, false, false);
    gpio_ll_set_output_enable_ctrl(&GPIO, PHY_DM_GPIO, false, false);
    gpio_ll_output_enable(&GPIO, PHY_DP_GPIO);
    gpio_ll_output_enable(&GPIO, PHY_DM_GPIO);
}

void phy_float(void)
{
    route_spi();
}

void phy_lines(int *dp, int *dm)
{
    *dp = gpio_get_level(PHY_DP_GPIO);
    *dm = gpio_get_level(PHY_DM_GPIO);
}

void phy_set_pulls(int dp_pull, int dm_pull)
{
    usb_serial_jtag_pull_override_vals_t pv = {
        .dp_pu = dp_pull > 0, .dp_pd = dp_pull < 0,
        .dm_pu = dm_pull > 0, .dm_pd = dm_pull < 0,
    };
    usb_serial_jtag_ll_phy_enable_pull_override(&pv);
}

static void IRAM_ATTR dma_prepare(dma_descriptor_t *txd, dma_descriptor_t *rxd)
{
    spi_dev_t *hw = HW;
    spi_ll_dma_rx_enable(hw, 0);
    spi_ll_dma_tx_enable(hw, 0);
    if (rxd) {
        gdma_reset(s_drx);
        spi_ll_dma_rx_fifo_reset(hw);
        spi_ll_infifo_full_clr(hw);
        spi_ll_dma_rx_enable(hw, 1);
        gdma_start(s_drx, (intptr_t)rxd);
    }
    if (txd) {
        gdma_reset(s_dtx);
        spi_ll_dma_tx_fifo_reset(hw);
        spi_ll_outfifo_empty_clr(hw);
        spi_ll_dma_tx_enable(hw, 1);
        gdma_start(s_dtx, (intptr_t)txd);
    }
}

// TX FIFO ran empty in the middle of DOUT (DMA fell behind due to bus contention) - the packet on the wire is broken.
// RX FIFO overflowed - the capture is broken. In both cases the transaction counts as failed.
#define FIFO_ERR_MASK (SPI_MST_TX_AFIFO_REMPTY_ERR_INT_RAW_M | SPI_MST_RX_AFIFO_WFULL_ERR_INT_RAW_M)
uint32_t g_phy_tx_underruns, g_phy_rx_overruns;

static int check_fifo_errors(void)
{
    if (!(g_phy_last_raw & FIFO_ERR_MASK)) {
        return 0;
    }
    if (g_phy_last_raw & SPI_MST_TX_AFIFO_REMPTY_ERR_INT_RAW_M) {
        g_phy_tx_underruns++;
    }
    if (g_phy_last_raw & SPI_MST_RX_AFIFO_WFULL_ERR_INT_RAW_M) {
        g_phy_rx_overruns++;
    }
    return -3;
}

static int IRAM_ATTR wait_flag(volatile uint32_t *reg, uint32_t mask, int timeout_us)
{
    // Wi-Fi may preempt the task for hundreds of microseconds, so the flag is checked once more after the timeout:
    // the transaction runs in hardware and has usually finished by then.
    int64_t t0 = esp_timer_get_time();
    int64_t prev = t0;
    while (!(*reg & mask)) {
        int64_t now = esp_timer_get_time();
        // Gap between consecutive polls = how long the CPU was taken from the task (interrupts).
        if (now - prev > g_phy_max_stall) {
            g_phy_max_stall = now - prev;
        }
        prev = now;
        if (now - t0 > timeout_us + 5000) {
            return (*reg & mask) ? 0 : -1;
        }
    }
    int64_t total = esp_timer_get_time() - t0;
    if (total > g_phy_max_wait) {
        g_phy_max_wait = total;
    }
    return 0;
}

// Transaction in flight: phy_start/phy_sct_start launch it, phy_wait waits for it.
// While DMA and SPI are busy the CPU is free (decode the previous packet, prepare the next one).
static int s_busy;        // 0 - none, 1 - regular, 2 - SCT
static int s_busy_clk;
static uint32_t s_sct_user;

int IRAM_ATTR phy_start(const uint8_t *tx, int tx_clk, uint8_t *rx, int rx_clk)
{
    spi_dev_t *hw = HW;
    if ((tx_clk && rx_clk && tx_clk != rx_clk) || tx_clk > PHY_MAX_CLK || rx_clk > PHY_MAX_CLK) {
        return -2;
    }
    int clk = tx_clk ? tx_clk : rx_clk;
    if (clk <= 0) {
        return -2;
    }
    if (tx_clk) {
        link_desc(s_txd, MAX_DESC, (void *)tx, (tx_clk + 3) / 4, false);
    }
    if (rx_clk) {
        link_desc(s_rxd, MAX_DESC, rx, (rx_clk + 3) / 4, true);
    }
    spi_ll_conf_state_enable(hw, false);
    hw->user.usr_mosi = tx_clk ? 1 : 0;
    hw->user.usr_miso = rx_clk ? 1 : 0;
    hw->ms_dlen.ms_data_bitlen = clk * 2 - 1;
    dma_prepare(tx_clk ? s_txd : NULL, rx_clk ? s_rxd : NULL);
    hw->dma_int_clr.val = 0xFFFFFFFF;
    if (g_phy_prefill_us) {
        esp_rom_delay_us(g_phy_prefill_us);
    }
    spi_ll_apply_config(hw);
    spi_ll_user_start(hw);
    s_busy = 1;
    s_busy_clk = clk;
    return 0;
}

int IRAM_ATTR phy_wait(void)
{
    spi_dev_t *hw = HW;
    int kind = s_busy;
    s_busy = 0;
    if (kind == 1) {
        // The transaction length is known: clk*2 cycles of 12.5 ns plus a margin.
        if (wait_flag(&hw->dma_int_raw.val, SPI_TRANS_DONE_INT_RAW_M, 200 + s_busy_clk / 20) < 0) {
            ESP_LOGE(TAG, "transaction timeout, raw=%08lx", (unsigned long)hw->dma_int_raw.val);
            base_config();
            return -1;
        }
        g_phy_last_raw = hw->dma_int_raw.val;
        return check_fifo_errors();
    }
    if (kind == 2) {
        int r = wait_flag(&hw->dma_int_raw.val, SPI_DMA_SEG_TRANS_DONE_INT_RAW_M, 500 + s_busy_clk / 20);
        g_phy_last_raw = hw->dma_int_raw.val;
        bool magic = hw->dma_int_raw.seg_magic_err;
        hw->slave.usr_conf = 0;
        // CONF overwrote USER/MS_DLEN - restore the base values for regular transactions
        hw->user.val = s_sct_user;
        spi_ll_apply_config(hw);
        if (r < 0 || magic) {
            ESP_LOGE(TAG, "SCT: %s, int_raw=%08lx", magic ? "magic error" : "timeout", (unsigned long)g_phy_last_raw);
            base_config();
            return -1;
        }
        return check_fifo_errors();
    }
    return -2;
}

int IRAM_ATTR phy_xfer(int tx_clk, int rx_clk)
{
    int r = phy_start(s_tx, tx_clk, s_rx, rx_clk);
    return r ? r : phy_wait();
}

// Compact CONF buffer: mask + USER + USER1 + MS_DLEN (4 words).
// The IDF format (mask 0x7FFF with 14 registers) eats an extra data word on the C3: SPI reads
// 15 registers, the next segment's configuration gets shifted and a "magic error" is raised. The scheme
// comes from LovyanGFX (PR #930), which also measured that a PREP phase (cs_setup) is needed between CONF
// and DOUT, otherwise the first byte of the segment is taken from the stale FIFO contents.
#define SCT_MAGIC 0xA
#define SCT_BITMAP ((SCT_MAGIC << 28) | (1u << 3) | (1u << 4) | (1u << 6))
#define SCT_CONF_WORDS 4

int IRAM_ATTR phy_xfer_sct(const phy_seg_t *segs, int nseg, int conf_bitlen)
{
    int r = phy_sct_start(segs, nseg, conf_bitlen);
    return r ? r : phy_wait();
}

int IRAM_ATTR phy_sct_start(const phy_seg_t *segs, int nseg, int conf_bitlen)
{
    spi_dev_t *hw = HW;
    if (nseg < 1 || nseg > 4) {
        return -2;
    }
    int ntx = 0, nrx = 0;
    dma_descriptor_t *tx_tail = NULL, *rx_tail = NULL;
    int total_clk = 0;
    uint32_t user_base = hw->user.val & ~(SPI_USR_MOSI_M | SPI_USR_MISO_M | SPI_USR_CONF_NXT_M);
    for (int i = 0; i < nseg; i++) {
        const phy_seg_t *s = &segs[i];
        if (s->tx_clk && s->rx_clk && s->tx_clk != s->rx_clk) {
            return -2;
        }
        int clk = s->tx_clk ? s->tx_clk : s->rx_clk;
        total_clk += clk;
        uint32_t *cb = s_conf[i];
        uint32_t user = user_base | SPI_CS_SETUP_M;
        if (s->tx_clk) {
            user |= SPI_USR_MOSI_M;
        }
        if (s->rx_clk) {
            user |= SPI_USR_MISO_M;
        }
        if (i != nseg - 1) {
            user |= SPI_USR_CONF_NXT_M;
        }
        cb[0] = SCT_BITMAP;
        cb[1] = user;
        cb[2] = hw->user1.val;
        cb[3] = clk * 2 - 1;

        // TX chain: [conf][data] per segment; data is split strictly at segment boundaries.
        int n = link_desc(&s_txd[ntx], MAX_DESC * 2 - ntx, cb, SCT_CONF_WORDS * 4, false);
        if (tx_tail) {
            tx_tail->next = &s_txd[ntx];
        }
        tx_tail = &s_txd[ntx + n - 1];
        ntx += n;
        if (s->tx_clk) {
            n = link_desc(&s_txd[ntx], MAX_DESC * 2 - ntx, (void *)s->tx, (s->tx_clk + 3) / 4, false);
            tx_tail->next = &s_txd[ntx];
            tx_tail = &s_txd[ntx + n - 1];
            ntx += n;
        }
        if (s->rx_clk) {
            n = link_desc(&s_rxd[nrx], MAX_DESC - nrx, s->rx, (s->rx_clk + 3) / 4, true);
            if (rx_tail) {
                rx_tail->next = &s_rxd[nrx];
            }
            rx_tail = &s_rxd[nrx + n - 1];
            nrx += n;
        }
    }

    hw->dma_int_clr.val = 0xFFFFFFFF;
    dma_prepare(s_txd, nrx ? s_rxd : NULL);
    spi_ll_set_conf_phase_bits_len(hw, conf_bitlen);
    hw->slave.dma_seg_magic_value = SCT_MAGIC;
    hw->slave.usr_conf = 1;
    // magic and usr_conf must reach the SPI clock domain before USR (otherwise an instant magic error)
    spi_ll_apply_config(hw);
    if (g_phy_prefill_us) {
        esp_rom_delay_us(g_phy_prefill_us);
    }
    spi_ll_user_start(hw);
    s_busy = 2;
    s_busy_clk = total_clk;
    s_sct_user = user_base | SPI_CS_SETUP_M;
    return 0;
}

void phy_hard_reset(void)
{
    PERIPH_RCC_ATOMIC() {
        spi_ll_reset_register(SPI2_HOST);
    }
    base_config();
}
