// OTA over HTTP: curl --data-binary @build/usbip_bridge.bin http://<ip>:8080/ota
// This is the main way to reflash: the built-in USB is taken by the host.
#include <stdlib.h>
#include <string.h>
#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "ota";

static void restart_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
}

static esp_err_t ota_post(httpd_req_t *req)
{
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    esp_ota_handle_t h;
    if (esp_ota_begin(part, OTA_SIZE_UNKNOWN, &h) != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "ota_begin");
    }
    static char buf[1024];
    int left = req->content_len;
    while (left > 0) {
        int n = httpd_req_recv(req, buf, left < (int)sizeof(buf) ? left : (int)sizeof(buf));
        if (n == HTTPD_SOCK_ERR_TIMEOUT) {
            continue;
        }
        if (n <= 0) {
            esp_ota_abort(h);
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "recv");
        }
        if (esp_ota_write(h, buf, n) != ESP_OK) {
            esp_ota_abort(h);
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "write");
        }
        left -= n;
    }
    if (esp_ota_end(h) != ESP_OK || esp_ota_set_boot_partition(part) != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "end");
    }
    ESP_LOGI(TAG, "wrote %d bytes to %s, rebooting", req->content_len, part->label);
    httpd_resp_sendstr(req, "ok, rebooting\n");
    xTaskCreate(restart_task, "rst", 2048, NULL, 5, NULL);
    return ESP_OK;
}

static esp_err_t reboot_post(httpd_req_t *req)
{
    httpd_resp_sendstr(req, "rebooting\n");
    xTaskCreate(restart_task, "rst", 2048, NULL, 5, NULL);
    return ESP_OK;
}

// Raw TCP upload speed test: curl -o NUL http://<ip>:8080/blob?kb=512
static esp_err_t blob_get(httpd_req_t *req)
{
    char q[32], v[12];
    int kb = 256;
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK && httpd_query_key_value(q, "kb", v, sizeof(v)) == ESP_OK) {
        kb = atoi(v);
    }
    static char buf[1024];
    memset(buf, 'x', sizeof(buf));
    httpd_resp_set_type(req, "application/octet-stream");
    for (int i = 0; i < kb; i++) {
        if (httpd_resp_send_chunk(req, buf, sizeof(buf)) != ESP_OK) {
            return ESP_FAIL;
        }
    }
    return httpd_resp_send_chunk(req, NULL, 0);
}

void ota_start(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = 8080;
    cfg.ctrl_port = 32769;
    cfg.recv_wait_timeout = 10;
    httpd_handle_t srv;
    if (httpd_start(&srv, &cfg) != ESP_OK) {
        ESP_LOGE(TAG, "httpd failed to start");
        return;
    }
    httpd_uri_t u1 = { .uri = "/ota", .method = HTTP_POST, .handler = ota_post };
    httpd_uri_t u2 = { .uri = "/reboot", .method = HTTP_POST, .handler = reboot_post };
    httpd_register_uri_handler(srv, &u1);
    httpd_register_uri_handler(srv, &u2);
    httpd_uri_t u3 = { .uri = "/blob", .method = HTTP_GET, .handler = blob_get };
    httpd_register_uri_handler(srv, &u3);
    ESP_LOGI(TAG, "OTA at http://<ip>:8080/ota");
}
