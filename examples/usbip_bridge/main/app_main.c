#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "esp_app_desc.h"
#include "esp_attr.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "netlog.h"
#include "usb_host.h"
#include "usb_phy.h"
#include "trace.h"

#include "uh_console.h"
#include "usbip.h"

void ota_start(void);
void panicrec_init(void);

static const char *TAG = "main";
static esp_netif_t *s_netif;
static EventGroupHandle_t s_ev;
static int s_auto;

// Two networks: primary and backup. After three failed attempts in a row - switch to the other one.
static const char *s_ssid[2] = { CONFIG_C3U_WIFI_SSID, CONFIG_C3U_WIFI2_SSID };
static const char *s_pass[2] = { CONFIG_C3U_WIFI_PASS, CONFIG_C3U_WIFI2_PASS };
static int s_net, s_fails;
static volatile int64_t s_got_ip_time; // 0 - no IP

static void wifi_use(int i)
{
    wifi_config_t wc = { 0 };
    strlcpy((char *)wc.sta.ssid, s_ssid[i], sizeof(wc.sta.ssid));
    strlcpy((char *)wc.sta.password, s_pass[i], sizeof(wc.sta.password));
    esp_wifi_set_config(WIFI_IF_STA, &wc);
    s_net = i;
    ESP_LOGI(TAG, "network %s", s_ssid[i]);
}

static void on_wifi(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *d = data;
        ESP_LOGW(TAG, "Wi-Fi disconnected, reason %d, free heap %u", d->reason, (unsigned)esp_get_free_heap_size());
        s_got_ip_time = 0;
        if (++s_fails >= 3 && strlen(s_ssid[!s_net]) > 0) {
            s_fails = 0;
            wifi_use(!s_net);
        }
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        s_fails = 0;
        s_got_ip_time = esp_timer_get_time();
        ip_event_got_ip_t *e = data;
        ESP_LOGI(TAG, "IP " IPSTR, IP2STR(&e->ip_info.ip));
        xEventGroupSetBits(s_ev, 1);
    }
}

static void wifi_start(void)
{
    s_ev = xEventGroupCreate();
    esp_netif_init();
    esp_event_loop_create_default();
    s_netif = esp_netif_create_default_wifi_sta();
    esp_netif_set_hostname(s_netif, CONFIG_C3U_HOSTNAME);
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_wifi, NULL);
    esp_wifi_set_mode(WIFI_MODE_STA);
    // Country code sets the allowed channels: a Windows hotspot may sit on 12-13, the default region scans 1-11.
    if (strlen(CONFIG_C3U_WIFI_COUNTRY) == 2) {
        esp_wifi_set_country_code(CONFIG_C3U_WIFI_COUNTRY, false);
    }
    wifi_use(0);
    esp_wifi_start();
    // No power saving: otherwise every USB/IP packet gets up to hundreds of ms of latency.
    esp_wifi_set_ps(WIFI_PS_NONE);
}

// What got stuck before the watchdog fired: survives the reboot (uninitialized RTC memory).
static RTC_NOINIT_ATTR char s_wdt_task[16];
static RTC_NOINIT_ATTR uint32_t s_wdt_magic;
#define WDT_MAGIC 0x57445421

// Called from the task watchdog interrupt before the panic.
void esp_task_wdt_isr_user_handler(void)
{
    const char *n = pcTaskGetName(NULL);
    strlcpy(s_wdt_task, n ? n : "?", sizeof(s_wdt_task));
    s_wdt_magic = WDT_MAGIC;
}

static const char *reset_name(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON: return "power-on";
    case ESP_RST_SW: return "software";
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_INT_WDT: return "interrupt watchdog";
    case ESP_RST_TASK_WDT: return "task watchdog";
    case ESP_RST_WDT: return "watchdog";
    case ESP_RST_BROWNOUT: return "brownout";
    default: return "other";
    }
}

// Failed allocations: when the heap runs short Wi-Fi silently drops frames; this shows whether it happened.
static volatile uint32_t s_alloc_fail;
static volatile uint32_t s_alloc_fail_max;

static void alloc_failed(size_t size, uint32_t caps, const char *func)
{
    s_alloc_fail++;
    if (size > s_alloc_fail_max) {
        s_alloc_fail_max = size;
    }
}

static void cmd_info(int argc, char **argv)
{
    con_printf("last reset: %s%s%s\r\n", reset_name(esp_reset_reason()),
               s_wdt_magic == WDT_MAGIC ? ", watchdog caught task " : "",
               s_wdt_magic == WDT_MAGIC ? s_wdt_task : "");
    esp_netif_ip_info_t ip;
    esp_netif_get_ip_info(s_netif, &ip);
    wifi_ap_record_t ap;
    int rssi = esp_wifi_sta_get_ap_info(&ap) == ESP_OK ? ap.rssi : 0;
    con_printf("%s, IP " IPSTR ", RSSI %d, free %u (min %u), auto=%d\r\n", esp_app_get_description()->version,
               IP2STR(&ip.ip), rssi, (unsigned)esp_get_free_heap_size(), (unsigned)esp_get_minimum_free_heap_size(),
               s_auto);
    con_printf("failed mallocs: %lu (largest %lu bytes)\r\n", (unsigned long)s_alloc_fail,
               (unsigned long)s_alloc_fail_max);
}

// While on the backup network, look for the primary one once a minute and return to it.
// No scanning while a USB/IP client is attached: a scan takes the radio off channel for ~120 ms on each
// of 13 channels (transfers stall for ~1.5 s, TCP retransmits of 1 s happen), and switching networks
// would break the session anyway.
static void net_return_task(void *arg)
{
    int64_t no_ip_since = 0;
    int low_mem = 0;
    for (int tick = 1;; tick++) {
        vTaskDelay(pdMS_TO_TICKS(10000));
        // Memory every 10 s - to the log (and the "black box"), plus a low-memory watchdog: Wi-Fi dies without memory.
        extern volatile int g_urb_count, g_urb_bytes;
        size_t fr = esp_get_free_heap_size();
        ESP_LOGI(TAG, "memory: free %u, min %u, block %u, URB %d (%d bytes)", (unsigned)fr,
                 (unsigned)esp_get_minimum_free_heap_size(),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT), g_urb_count, g_urb_bytes);
        if (fr < 12000) {
            if (++low_mem >= 2) {
                ESP_LOGE(TAG, "out of memory - rebooting");
                vTaskDelay(pdMS_TO_TICKS(200));
                esp_restart();
            }
        } else {
            low_mem = 0;
        }
        // Network watchdog: no IP for over a minute - reboot (without a network the board is unreachable).
        if (s_got_ip_time == 0) {
            if (!no_ip_since) {
                no_ip_since = esp_timer_get_time();
            } else if (esp_timer_get_time() - no_ip_since > 60000000) {
                ESP_LOGE(TAG, "no network for over a minute - rebooting");
                vTaskDelay(pdMS_TO_TICKS(200));
                esp_restart();
            }
        } else {
            no_ip_since = 0;
        }
        if (tick % 6 || s_net == 0 || strlen(s_ssid[0]) == 0 || usbip_attached()) {
            continue;
        }
        wifi_scan_config_t sc = { .ssid = (uint8_t *)s_ssid[0] };
        if (esp_wifi_scan_start(&sc, true) != ESP_OK) {
            continue;
        }
        uint16_t n = 0;
        esp_wifi_scan_get_ap_num(&n);
        esp_wifi_clear_ap_list();
        if (n > 0) {
            ESP_LOGI(TAG, "primary network visible again - switching");
            s_fails = 0;
            wifi_use(0);
            esp_wifi_disconnect(); // the disconnect handler reconnects with the new config
        }
    }
}

static void cmd_reboot(int argc, char **argv) { esp_restart(); }

static void cmd_scan(int argc, char **argv)
{
    wifi_scan_config_t sc = { .show_hidden = true };
    if (esp_wifi_scan_start(&sc, true) != ESP_OK) {
        con_printf("scan failed to start\r\n");
        return;
    }
    uint16_t n = 20;
    wifi_ap_record_t ap[20];
    esp_wifi_scan_get_ap_records(&n, ap);
    for (int i = 0; i < n; i++) {
        con_printf("  %-32s channel %2d  RSSI %4d  auth %d\r\n", (char *)ap[i].ssid, ap[i].primary, ap[i].rssi,
                   ap[i].authmode);
    }
}

// CPU load per task over the interval between two "top" calls (from FreeRTOS run-time counters).
static void cmd_top(int argc, char **argv)
{
    static TaskStatus_t prev[32];
    static int nprev;
    static uint32_t prev_total;
    TaskStatus_t cur[32];
    uint32_t total;
    int n = uxTaskGetSystemState(cur, 32, &total);
    uint32_t dt = total - prev_total;
    con_printf("%-12s %8s\r\n", "task", "CPU %");
    for (int i = 0; i < n; i++) {
        uint32_t was = 0;
        for (int j = 0; j < nprev; j++) {
            if (prev[j].xHandle == cur[i].xHandle) {
                was = prev[j].ulRunTimeCounter;
            }
        }
        uint32_t d = cur[i].ulRunTimeCounter - was;
        if (dt && d * 1000ULL / dt >= 5) {
            con_printf("%-12s %5lu.%lu\r\n", cur[i].pcTaskName, (unsigned long)(d * 100ULL / dt),
                       (unsigned long)(d * 1000ULL / dt % 10));
        }
    }
    memcpy(prev, cur, sizeof(TaskStatus_t) * n);
    nprev = n;
    prev_total = total;
}

static void cmd_auto(int argc, char **argv)
{
    if (argc > 1) {
        s_auto = atoi(argv[1]);
        nvs_handle_t h;
        if (nvs_open("c3u", NVS_READWRITE, &h) == ESP_OK) {
            nvs_set_i32(h, "auto", s_auto);
            nvs_commit(h);
            nvs_close(h);
        }
    }
    con_printf("auto-enumeration at startup: %d\r\n", s_auto);
}

// "Production" mode: the host takes the pins right away, the device is enumerated automatically, again after unplug.
static void auto_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(3000));
    phy_take_pins();
    for (;;) {
        int dp, dm;
        phy_lines(&dp, &dm);
        if (!g_dev.present && dp && !dm) {
            int r = uh_enumerate();
            ESP_LOGI(TAG, "auto-enumeration: %s", uh_err(r));
        }
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

void app_main(void)
{
    heap_caps_register_failed_alloc_callback(alloc_failed);
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    nvs_handle_t h;
    if (nvs_open("c3u", NVS_READONLY, &h) == ESP_OK) {
        int32_t v = 0;
        nvs_get_i32(h, "auto", &v);
        s_auto = v;
        nvs_close(h);
    }

    if (strlen(CONFIG_C3U_WIFI_SSID) == 0) {
        ESP_LOGE(TAG, "Wi-Fi is not configured: set CONFIG_C3U_WIFI_SSID in sdkconfig.defaults.local");
    }
    wifi_start();
    netlog_start();
    ota_start();
    panicrec_init();
    // library console -> the example's TCP console
    uh_console_t con = { .printf = con_printf, .hexdump = con_hexdump, .cmd_register = cmd_register,
                         .usb_console = netlog_stdout };
    uh_console_bind(&con);
    uh_init();
    selftest_init();
    usbip_start();
    trace_init();
    cmd_register("info", "IP, memory, version", cmd_info);
    cmd_register("reboot", "reboot", cmd_reboot);
    cmd_register("scan", "visible Wi-Fi networks", cmd_scan);
    xTaskCreate(net_return_task, "netret", 3072, NULL, 2, NULL);
    cmd_register("top", "CPU load per task since the previous call", cmd_top);
    cmd_register("auto", "auto 0|1 - take the pins and enumerate right at startup", cmd_auto);

    xEventGroupWaitBits(s_ev, 1, pdFALSE, pdTRUE, pdMS_TO_TICKS(15000));
    if (s_auto) {
        xTaskCreate(auto_task, "auto", 4096, NULL, 4, NULL);
    } else {
        ESP_LOGI(TAG, "pins belong to USB-JTAG; in the console (telnet <ip> 23): take / st ... / enum");
    }
}
