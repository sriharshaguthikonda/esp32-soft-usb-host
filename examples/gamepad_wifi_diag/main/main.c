/* Credential-free diagnostic using the upstream GPL-3.0 software USB host. */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "usb_host.h"
#include "usb_phy.h"
#include "usb_line.h"
#include "uh_console.h"
#include "freertos/semphr.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "nvs_flash.h"
#include <stdarg.h>
#include <stdlib.h>
#include "freertos/event_groups.h"
#include "driver/gpio.h"
#include "esp_ota_ops.h"
#include "esp_app_desc.h"
#include "esp_system.h"

/* Keep a bounded log in RAM; network I/O never runs in the USB task. */
#define LOG_CAP 8192
static char log_buf[LOG_CAP];
static size_t log_len;
static SemaphoreHandle_t log_lock;

static void diag_log(const char *fmt, ...)
{
    char line[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    size_t n = strlen(line);
    if (!log_lock || xSemaphoreTake(log_lock, 0) != pdTRUE) return;
    if (log_len + n >= LOG_CAP) {
        size_t drop = log_len + n - LOG_CAP + 1;
        memmove(log_buf, log_buf + drop, log_len - drop);
        log_len -= drop;
    }
    memcpy(log_buf + log_len, line, n);
    log_len += n;
    log_buf[log_len] = 0;
    xSemaphoreGive(log_lock);
}

static esp_err_t get_log(httpd_req_t *req)
{
    char *snapshot = malloc(LOG_CAP);
    if (!snapshot) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No memory");
    xSemaphoreTake(log_lock, portMAX_DELAY);
    size_t n = log_len;
    memcpy(snapshot, log_buf, n);
    xSemaphoreGive(log_lock);
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t result = httpd_resp_send(req, snapshot, n);
    free(snapshot);
    return result;
}


/* OTA is limited to the local AP and requires physical consent on the
 * C3 Super Mini BOOT switch (GPIO9, active low). Release before reboot. */
#define OTA_BOOT_GPIO GPIO_NUM_9
#define OTA_REQUEST (1U << 0)
#define OTA_PAUSED (1U << 1)
static EventGroupHandle_t ota_events;

static void pause_for_ota(void)
{
    if (!(xEventGroupGetBits(ota_events) & OTA_REQUEST)) return;
    uh_stop_sof();
    xEventGroupSetBits(ota_events, OTA_PAUSED);
    while (xEventGroupGetBits(ota_events) & OTA_REQUEST)
        vTaskDelay(pdMS_TO_TICKS(20));
    xEventGroupClearBits(ota_events, OTA_PAUSED);
}

static esp_err_t post_ota(httpd_req_t *req)
{
    char consent[8];
    if (httpd_req_get_hdr_value_str(req, "X-C3-OTA", consent, sizeof(consent)) != ESP_OK ||
        strcmp(consent, "1") || gpio_get_level(OTA_BOOT_GPIO) != 0)
        return httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "Hold BOOT and click Upload");
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (!part || req->content_len <= 0 || (size_t)req->content_len > part->size)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid app size or OTA partition");
    xEventGroupClearBits(ota_events, OTA_PAUSED);
    xEventGroupSetBits(ota_events, OTA_REQUEST);
    if (!(xEventGroupWaitBits(ota_events, OTA_PAUSED, pdFALSE, pdTRUE,
                             pdMS_TO_TICKS(5000)) & OTA_PAUSED)) {
        xEventGroupClearBits(ota_events, OTA_REQUEST);
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "USB did not pause");
    }
    esp_ota_handle_t handle;
    esp_err_t err = esp_ota_begin(part, req->content_len, &handle);
    if (err == ESP_OK) {
        char buf[1024];
        size_t left = req->content_len;
        while (left) {
            int got = httpd_req_recv(req, buf, left < sizeof(buf) ? left : sizeof(buf));
            if (got <= 0) { err = ESP_FAIL; break; }
            err = esp_ota_write(handle, buf, got);
            if (err != ESP_OK) break;
            left -= got;
        }
        if (err != ESP_OK) esp_ota_abort(handle);
        else err = esp_ota_end(handle);
        if (err == ESP_OK) {
            esp_app_desc_t next;
            err = esp_ota_get_partition_description(part, &next);
            if (err == ESP_OK && strncmp(next.project_name, esp_app_get_description()->project_name,
                                         sizeof(next.project_name)))
                err = ESP_ERR_INVALID_ARG;
        }
        if (err == ESP_OK) err = esp_ota_set_boot_partition(part);
    }
    if (err != ESP_OK) {
        xEventGroupClearBits(ota_events, OTA_REQUEST);
        diag_log("OTA failed: %s\n", esp_err_to_name(err));
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, esp_err_to_name(err));
    }
    httpd_resp_sendstr(req, "Update verified. Release BOOT; rebooting.");
    /* Wait for release to avoid entering the ROM download mode. */
    while (gpio_get_level(OTA_BOOT_GPIO) == 0) vTaskDelay(pdMS_TO_TICKS(100));
    vTaskDelay(pdMS_TO_TICKS(400));
    esp_restart();
    return ESP_OK;
}

static esp_err_t get_page(httpd_req_t *req)
{
    static const char page[] =
        "<!doctype html><meta name=viewport content='width=device-width,initial-scale=1'>"
        "<title>C3 USB diagnostics</title><style>body{font:16px system-ui;margin:18px}pre{white-space:pre-wrap;overflow-wrap:anywhere}</style>"
        "<h2>C3 USB diagnostics</h2><p>Read-only live log. Move sticks or press buttons. <a href='/log'>Raw log</a></p>"
        "<p>Firmware update (app BIN only): <input id=f type=file accept='.bin'> <button id=u>Upload</button></p>"
        "<p>Hold BOOT when clicking Upload, then release it. Do not remove power.</p><pre id=s></pre>"
        "<pre id=l>Connecting...</pre><script>"
        "let updating=false;document.getElementById('u').onclick=async()=>{let f=document.getElementById('f').files[0],s=document.getElementById('s');"
        "if(!f||!confirm('Upload diagnostic app binary?'))return;updating=true;s.textContent='Uploading...';"
        "try{let r=await fetch('/ota',{method:'POST',headers:{'X-C3-OTA':'1'},body:f});s.textContent=await r.text();}catch(e){s.textContent=e;}finally{updating=false;}};"
        "async function poll(){try{if(updating){setTimeout(poll,1000);return;}let r=await fetch('/log',{cache:'no-store'});if(!r.ok)throw Error(r.status);"
        "document.getElementById('l').textContent=await r.text()}catch(e){document.getElementById('l').textContent='Connection lost: '+e}"
        "setTimeout(poll,1000)}poll();</script>";
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_sendstr(req, page);
}

static void wifi_diag_start(void)
{
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        r = nvs_flash_init();
    }
    ESP_ERROR_CHECK(r);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_netif_create_default_wifi_ap() ? ESP_OK : ESP_FAIL);
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    wifi_config_t config = { .ap = {
        .ssid = "ZEB-C3-DIAG", .password = "c3diag123", .channel = 6,
        .max_connection = 1, .authmode = WIFI_AUTH_WPA2_PSK
    }};
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &config));
    ESP_ERROR_CHECK(esp_wifi_start());
    gpio_config_t boot = {.pin_bit_mask=1ULL << OTA_BOOT_GPIO, .mode=GPIO_MODE_INPUT,
                          .pull_up_en=GPIO_PULLUP_ENABLE, .pull_down_en=GPIO_PULLDOWN_DISABLE,
                          .intr_type=GPIO_INTR_DISABLE};
    ESP_ERROR_CHECK(gpio_config(&boot));
    httpd_config_t http = HTTPD_DEFAULT_CONFIG();
    http.recv_wait_timeout = 10;
    http.stack_size = 8192;
    httpd_handle_t server = NULL;
    ESP_ERROR_CHECK(httpd_start(&server, &http));
    const httpd_uri_t root = {.uri="/", .method=HTTP_GET, .handler=get_page};
    const httpd_uri_t log = {.uri="/log", .method=HTTP_GET, .handler=get_log};
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &root));
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &log));
    const httpd_uri_t ota = {.uri="/ota", .method=HTTP_POST, .handler=post_ota};
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &ota));
}

static unsigned le16(const uint8_t *p) { return p[0] | ((unsigned)p[1] << 8); }

void app_main(void)
{
    log_lock = xSemaphoreCreateMutex();
    configASSERT(log_lock);
    ota_events = xEventGroupCreate();
    configASSERT(ota_events);
    wifi_diag_start();
    diag_log("C3 USB full-speed diagnostic (Wi-Fi AP; BLE off).\n");
    uh_console_t console = {.printf=diag_log};
    uh_console_bind(&console);
    uh_init();
    phy_take_pins();
    vTaskDelay(pdMS_TO_TICKS(10));
    while (1) {
        pause_for_ota();
        int dp, dm;
        uh_lock();
        phy_lines(&dp, &dm);
        uh_unlock();
        diag_log("USB line sample D+=%d D-=%d; enumerating...\n", dp, dm);
        int r = uh_enumerate();
        if (r != UH_OK) {
            diag_log("Enumeration: %s\n", uh_err(r));
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        unsigned vid = le16(g_dev.dev_desc + 8), product = le16(g_dev.dev_desc + 10);
        diag_log("VID:PID %04x:%04x\n", vid, product);
        if (g_dev.cfg_len < 9 || g_dev.cfg_desc[5] == 0) {
            diag_log("Invalid configuration descriptor\n");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        uint8_t set_cfg[8] = {0, 9, g_dev.cfg_desc[5], 0, 0, 0, 0, 0};
        r = uh_control(g_dev.addr, set_cfg, NULL, NULL, 500);
        if (r != UH_OK) {
            diag_log("SET_CONFIGURATION: %s\n", uh_err(r));
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        memset(g_dev.toggle_in, 0, sizeof(g_dev.toggle_in));
        memset(g_dev.toggle_out, 0, sizeof(g_dev.toggle_out));
        int ep = 0;
        for (int i = 1; i < 16; ++i) {
            if (g_dev.type_in[i] == 3 && g_dev.mps_in[i] > 0 && g_dev.mps_in[i] <= 64) {
                diag_log("Interrupt IN 0x%02x: max packet %u, interval %u ms\n", 0x80 | i,
                       (unsigned)g_dev.mps_in[i], (unsigned)g_dev.interval_in[i]);
                if (!ep) ep = i;
            }
        }
        if (!ep) {
            diag_log("No supported interrupt IN endpoint\n");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        unsigned interval = g_dev.interval_in[ep] ? g_dev.interval_in[ep] : 1;
        uint8_t last[64] = {0}; int last_n = -1, errors = 0;
        unsigned reports = 0, lost = 0, naks = 0, faults = 0;
        TickType_t last_log = xTaskGetTickCount(), last_sample = last_log - pdMS_TO_TICKS(200);
        TickType_t next = xTaskGetTickCount();
        while (errors < 20 && !(xEventGroupGetBits(ota_events) & OTA_REQUEST)) {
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
                if ((n != last_n || memcmp(data, last, n)) &&
                    xTaskGetTickCount() - last_sample >= pdMS_TO_TICKS(200)) {
                    char line[256];
                    int pos = snprintf(line, sizeof(line), "report %u lost %u [%d]:", reports, lost, n);
                    for (int i = 0; i < n; ++i)
                        pos += snprintf(line + pos, sizeof(line) - pos, " %02x", data[i]);
                    diag_log("%s\n", line);
                    memcpy(last, data, n); last_n = n;
                    last_sample = xTaskGetTickCount();
                }
            } else if (r == UH_LOST) { ++lost; ++errors; }
            else if (r == UH_NAK) { ++naks; errors = 0; }
            else { ++faults; ++errors; }
            if (xTaskGetTickCount() - last_log >= pdMS_TO_TICKS(1000)) {
                diag_log("poll: reports=%u NAK=%u lost=%u faults=%u last=%s\n", reports, naks, lost, faults, uh_err(r));
                last_log = xTaskGetTickCount();
            }
            vTaskDelayUntil(&next, pdMS_TO_TICKS(interval));
        }
        if (!(xEventGroupGetBits(ota_events) & OTA_REQUEST))
            diag_log("Too many USB errors, retrying enumeration\n");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
