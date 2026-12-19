/* Experimental Xbox 360 USB to Xbox-style BLE bridge. GPL-3.0. */
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_hidd.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "usb_host.h"
#include "usb_phy.h"
#include "usb_line.h"
#include "xbox_descriptor.h"

static const char *TAG = "C3PAD";
static esp_hidd_dev_t *hid;
static EventGroupHandle_t ready;
static esp_hid_raw_report_map_t maps[] = {{.data=xbox_map, .len=sizeof(xbox_map)}};
static esp_hid_device_config_t hid_cfg = {
    .vendor_id=0x045e, .product_id=0x0b13, .version=0x0509,
    .device_name="ZEB C3 Xbox", .manufacturer_name="DIY",
    .serial_number="C3PAD", .report_maps=maps, .report_maps_len=1
};
static esp_ble_adv_params_t adv = {
    .adv_int_min=0x20, .adv_int_max=0x40, .adv_type=ADV_TYPE_IND,
    .own_addr_type=BLE_ADDR_TYPE_PUBLIC, .channel_map=ADV_CHNL_ALL,
    .adv_filter_policy=ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY
};
static uint8_t adv_bytes[] = {
    2,0x01,0x06, 3,0x03,0x12,0x18, 3,0x19,0xc4,0x03,
    12,0x09,'Z','E','B',' ','C','3',' ','X','b','o','x'
};
static void gap_cb(esp_gap_ble_cb_event_t evt, esp_ble_gap_cb_param_t *p)
{
    if (evt == ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT &&
        p->adv_data_raw_cmpl.status == ESP_BT_STATUS_SUCCESS) xEventGroupSetBits(ready,1);
    if (evt == ESP_GAP_BLE_SEC_REQ_EVT)
        esp_ble_gap_security_rsp(p->ble_security.ble_req.bd_addr,true);
    if (evt == ESP_GAP_BLE_AUTH_CMPL_EVT)
        ESP_LOGI(TAG,"BLE authentication success=%d",p->ble_security.auth_cmpl.success);
}
static void hid_cb(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)base; (void)data;
    if (id == ESP_HIDD_START_EVENT) xEventGroupSetBits(ready,2);
    if (id == ESP_HIDD_DISCONNECT_EVENT) esp_ble_gap_start_advertising(&adv);
}
static void ble_init(void)
{
    esp_err_t r=nvs_flash_init();
    if(r==ESP_ERR_NVS_NO_FREE_PAGES || r==ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase()); r=nvs_flash_init();
    }
    ESP_ERROR_CHECK(r);
    ready=xEventGroupCreate();
    configASSERT(ready);
    esp_bt_controller_config_t bc=BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bc));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BLE));
    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());
    ESP_ERROR_CHECK(esp_ble_gap_register_callback(gap_cb));
    ESP_ERROR_CHECK(esp_ble_gatts_register_callback(esp_hidd_gatts_event_handler));
    esp_ble_auth_req_t auth=ESP_LE_AUTH_REQ_SC_BOND;
    esp_ble_io_cap_t io=ESP_IO_CAP_NONE;
    uint8_t keys=ESP_BLE_ENC_KEY_MASK|ESP_BLE_ID_KEY_MASK, size=16;
    ESP_ERROR_CHECK(esp_ble_gap_set_security_param(ESP_BLE_SM_AUTHEN_REQ_MODE,&auth,sizeof(auth)));
    ESP_ERROR_CHECK(esp_ble_gap_set_security_param(ESP_BLE_SM_IOCAP_MODE,&io,sizeof(io)));
    ESP_ERROR_CHECK(esp_ble_gap_set_security_param(ESP_BLE_SM_SET_INIT_KEY,&keys,1));
    ESP_ERROR_CHECK(esp_ble_gap_set_security_param(ESP_BLE_SM_SET_RSP_KEY,&keys,1));
    ESP_ERROR_CHECK(esp_ble_gap_set_security_param(ESP_BLE_SM_MAX_KEY_SIZE,&size,1));
    ESP_ERROR_CHECK(esp_ble_gap_set_device_name(hid_cfg.device_name));
    ESP_ERROR_CHECK(esp_ble_gap_config_adv_data_raw(adv_bytes,sizeof(adv_bytes)));
    ESP_ERROR_CHECK(esp_hidd_dev_init(&hid_cfg,ESP_HID_TRANSPORT_BLE,hid_cb,&hid));
    if ((xEventGroupWaitBits(ready,3,pdFALSE,pdTRUE,pdMS_TO_TICKS(10000))&3)!=3) {
        ESP_LOGE(TAG,"BLE init timeout"); return;
    }
    ESP_ERROR_CHECK(esp_ble_gap_start_advertising(&adv));
}

static unsigned le16(const uint8_t *p) {return p[0]|((unsigned)p[1]<<8);}
static void put16(uint8_t *p,unsigned v) {p[0]=v&255;p[1]=v>>8;}
static uint16_t axis(uint16_t raw,bool invert)
{
    int32_t v=(int16_t)raw;
    return (uint16_t)(invert ? 32767-v : v+32768);
}
static void neutral(uint8_t out[16])
{
    memset(out,0,16);
    for(int i=0;i<8;i+=2) put16(out+i,32768);
}
static bool translate(const uint8_t *d,int n,uint8_t out[16])
{
    if(n<14 || d[0]!=0 || d[1]!=20) return false;
    neutral(out);
    put16(out,axis(le16(d+6),false)); put16(out+2,axis(le16(d+8),true));
    put16(out+4,axis(le16(d+10),false)); put16(out+6,axis(le16(d+12),true));
    put16(out+8,((unsigned)d[4]*1023+127)/255);
    put16(out+10,((unsigned)d[5]*1023+127)/255);
    unsigned b=le16(d+2), ob=0;
    static const uint16_t in[]={0x1000,0x2000,0x4000,0x8000,0x0100,0x0200,0x0020,0x0010,0x0400,0x0040,0x0080};
    static const uint16_t dst[]={1,2,8,16,64,128,0x400,0x800,0x1000,0x2000,0x4000};
    for(unsigned i=0;i<sizeof(in)/sizeof(in[0]);++i) if(b&in[i]) ob|=dst[i];
    static const uint8_t hats[16]={0,1,5,0,7,8,6,0,3,2,4,0,0,0,0,0};
    out[12]=hats[b&15]; put16(out+13,ob);
    return true;
}
static void notify(uint8_t report[16])
{
    if(hid && esp_hidd_dev_connected(hid)) esp_hidd_dev_input_set(hid,0,1,report,16);
}
static void usb_task(void *unused)
{
    (void)unused;
    uint8_t report[16], previous[16]; neutral(report); neutral(previous);
    uh_init();
    while(1) {
        neutral(report); notify(report);
        int r=uh_enumerate();
        if(r!=UH_OK) {vTaskDelay(pdMS_TO_TICKS(500));continue;}
        unsigned vid=le16(g_dev.dev_desc+8),pid=le16(g_dev.dev_desc+10);
        ESP_LOGI(TAG,"USB %04x:%04x",vid,pid);
        if(vid!=0x045e || pid!=0x028e || g_dev.cfg_len<9 || !g_dev.cfg_desc[5]) {
            ESP_LOGW(TAG,"Switch wired pad to Xbox 360 mode");
            vTaskDelay(pdMS_TO_TICKS(1000));continue;
        }
        uint8_t cfg[8]={0,9,g_dev.cfg_desc[5],0,0,0,0,0};
        if(uh_control(g_dev.addr,cfg,NULL,NULL,500)!=UH_OK) {
            vTaskDelay(pdMS_TO_TICKS(500));continue;
        }
        memset(g_dev.toggle_in,0,sizeof(g_dev.toggle_in));
        memset(g_dev.toggle_out,0,sizeof(g_dev.toggle_out));
        // Standard wired Xbox 360 input endpoint is 0x81; prefer it.
        int ep=0;
        for(int i=1;i<16;i++)
            if(g_dev.type_in[i]==3 && g_dev.mps_in[i]>=20 && g_dev.mps_in[i]<=64) {ep=i;break;}
        if(!ep) {ESP_LOGW(TAG,"No suitable Xbox input endpoint");vTaskDelay(pdMS_TO_TICKS(1000));continue;}
        unsigned interval=g_dev.interval_in[ep]?g_dev.interval_in[ep]:1;
        int errors=0; int64_t last_send=0,last_valid=esp_timer_get_time();
        TickType_t next=xTaskGetTickCount();
        while(errors<20) {
            uint8_t data[64],up=0;int n=0;
            uh_lock();
            r=uh_in(g_dev.addr,ep,data,g_dev.mps_in[ep],&n,&up);
            if((r==UH_OK || r==UH_LOST) && (up==PID_DATA1)==g_dev.toggle_in[ep]) g_dev.toggle_in[ep]^=1;
            else if(r==UH_OK) r=UH_NAK;
            uh_unlock();
            int64_t now=esp_timer_get_time();
            if(r==UH_OK) {
                errors=0;
                if(translate(data,n,report)) last_valid=now;
            } else if(r==UH_NAK) errors=0;
            else ++errors;
            // Conservative fail-safe for a lost stream, even if the device keeps NAKing.
            if(now-last_valid>1000000) neutral(report);
            if(memcmp(report,previous,16) || now-last_send>=50000) {
                notify(report); memcpy(previous,report,16); last_send=now;
            }
            vTaskDelayUntil(&next,pdMS_TO_TICKS(interval));
        }
        neutral(report);notify(report);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}
void app_main(void)
{
    ble_init();
    xTaskCreate(usb_task,"gamepad_usb",6144,NULL,5,NULL);
}
