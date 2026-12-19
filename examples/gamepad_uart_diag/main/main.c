/* Credential-free diagnostic using the upstream GPL-3.0 software USB host. */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "usb_host.h"
#include "usb_phy.h"
#include "usb_line.h"

static unsigned le16(const uint8_t *p) { return p[0] | ((unsigned)p[1] << 8); }

void app_main(void)
{
    printf("C3 USB full-speed diagnostic; UART0 115200. No Wi-Fi or BLE.\n");
    uh_init();
    while (1) {
        int r = uh_enumerate();
        if (r != UH_OK) {
            printf("Enumeration: %s\n", uh_err(r));
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        unsigned vid = le16(g_dev.dev_desc + 8), product = le16(g_dev.dev_desc + 10);
        printf("VID:PID %04x:%04x\n", vid, product);
        if (g_dev.cfg_len < 9 || g_dev.cfg_desc[5] == 0) {
            printf("Invalid configuration descriptor\n");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        uint8_t set_cfg[8] = {0, 9, g_dev.cfg_desc[5], 0, 0, 0, 0, 0};
        r = uh_control(g_dev.addr, set_cfg, NULL, NULL, 500);
        if (r != UH_OK) {
            printf("SET_CONFIGURATION: %s\n", uh_err(r));
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        memset(g_dev.toggle_in, 0, sizeof(g_dev.toggle_in));
        memset(g_dev.toggle_out, 0, sizeof(g_dev.toggle_out));
        int ep = 0;
        for (int i = 1; i < 16; ++i) {
            if (g_dev.type_in[i] == 3 && g_dev.mps_in[i] > 0 && g_dev.mps_in[i] <= 64) {
                printf("Interrupt IN 0x%02x: max packet %u, interval %u ms\n", 0x80 | i,
                       (unsigned)g_dev.mps_in[i], (unsigned)g_dev.interval_in[i]);
                if (!ep) ep = i;
            }
        }
        if (!ep) {
            printf("No supported interrupt IN endpoint\n");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        unsigned interval = g_dev.interval_in[ep] ? g_dev.interval_in[ep] : 1;
        uint8_t last[64] = {0}; int last_n = -1, errors = 0;
        unsigned reports = 0, lost = 0;
        TickType_t next = xTaskGetTickCount();
        while (errors < 20) {
            uint8_t data[64], pid = 0; int n = 0;
            uh_lock();
            r = uh_in(g_dev.addr, ep, data, g_dev.mps_in[ep], &n, &pid);
            if ((r == UH_OK || r == UH_LOST) && (pid == PID_DATA1) == g_dev.toggle_in[ep]) {
                g_dev.toggle_in[ep] ^= 1;
            } else if (r == UH_OK) {
                r = UH_NAK;
            }
            uh_unlock();
            if (r == UH_OK && n >= 0 && n <= 64) {
                ++reports; errors = 0;
                if (n != last_n || memcmp(data, last, n)) {
                    printf("report %u lost %u [%d]:", reports, lost, n);
                    for (int i = 0; i < n; ++i) printf(" %02x", data[i]);
                    printf("\n"); memcpy(last, data, n); last_n = n;
                }
            } else if (r == UH_LOST) { ++lost; ++errors; }
            else if (r == UH_NAK) { errors = 0; }
            else { ++errors; }
            vTaskDelayUntil(&next, pdMS_TO_TICKS(interval));
        }
        printf("Too many USB errors, retrying enumeration\n");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
