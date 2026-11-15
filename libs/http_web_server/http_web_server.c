#include "http_web_server.h"
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_http_server.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_err.h"
#include "sdkconfig.h"

#include "../device_state_tracker/device_state_tracker.h"
#include "../camera_driver/camera_driver.h"
#include "../custom_wifi/custom_wifi.h"

#define TAG "HttpWebServer"

#define CHECK_PERIOD_MS     CONFIG_WEB_SERVER_CHECK_PERIOD_MS
#define CONTROL_PORT        CONFIG_WEB_CONTROL_PORT
#define STREAM_PORT         CONFIG_WEB_STREAM_PORT

// Stream handler sonsuz döngüde çalışıp sunucu task'ını meşgul ettiği için
// stream ayrı bir httpd instance'ında (ayrı portta) çalışır. Böylece stream
// açıkken /status ve /capture cevap vermeye devam eder.
static httpd_handle_t s_control_server = NULL;
static httpd_handle_t s_stream_server = NULL;

static void start_web_servers(void);
static void stop_web_servers(void);

/*
 * Ana sayfa: stream görüntüsü ve durum bilgisi. Stream adresi, sayfanın açıldığı
 * host adı ve stream portundan JS ile oluşturulur. Harici CDN kullanılmaz.
 * Not: snprintf format string'i olduğu için metindeki yüzde işaretleri %% yazılır.
 */
static const char INDEX_HTML[] =
    "<!DOCTYPE html><html><head><meta charset=\"UTF-8\">"
    "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
    "<title>TrackBot</title>"
    "<style>"
    "body{font-family:sans-serif;background:#111;color:#eee;text-align:center;margin:0;padding:16px}"
    "img{width:100%%;max-width:640px;border:1px solid #444;background:#000}"
    "pre{display:inline-block;text-align:left;background:#222;padding:12px;border-radius:6px}"
    "a{color:#6cf}"
    "</style></head><body>"
    "<h2>ESP-IBVS-TrackBot</h2>"
    "<img id=\"s\" alt=\"stream\"><br>"
    "<p><a id=\"sl\"></a> | <a href=\"/capture\" target=\"_blank\">/capture</a> | <a href=\"/status\" target=\"_blank\">/status</a></p>"
    "<pre id=\"st\">...</pre>"
    "<script>"
    "var u=location.protocol+'//'+location.hostname+':" "%d" "/stream';"
    "document.getElementById('s').src=u;"
    "var l=document.getElementById('sl');l.href=u;l.textContent='/stream';"
    "function r(){fetch('/status').then(x=>x.json()).then(j=>{"
    "document.getElementById('st').textContent=JSON.stringify(j,null,2)}).catch(()=>{});}"
    "r();setInterval(r,1000);"
    "</script></body></html>";

static esp_err_t index_get_handler(httpd_req_t *req)
{
    char html[sizeof(INDEX_HTML) + 8];
    snprintf(html, sizeof(html), INDEX_HTML, STREAM_PORT);
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

/*
 * Durum bilgisi (JSON). PC tarafı debug ve ölçüm için kullanabilir.
 */
static esp_err_t status_get_handler(httpd_req_t *req)
{
    char json[384];
    snprintf(json, sizeof(json),
             "{"
             "\"error_mask\":%u,"
             "\"streaming\":%s,"
             "\"stream_fps\":%.1f,"
             "\"frame_size\":\"%s\","
             "\"ip\":\"%s\","
             "\"rssi\":%d,"
             "\"free_heap\":%u,"
             "\"free_psram\":%u,"
             "\"uptime_s\":%lld"
             "}",
             get_error_mask(),
             device_state->streaming ? "true" : "false",
             camera_get_stream_fps(),
             camera_get_frame_size_name(),
             wifi_get_ip(),
             wifi_get_rssi(),
             (unsigned int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned int)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
             esp_timer_get_time() / 1000000);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static const httpd_uri_t index_uri = {
    .uri      = "/",
    .method   = HTTP_GET,
    .handler  = index_get_handler,
    .user_ctx = NULL
};

static const httpd_uri_t status_uri = {
    .uri      = "/status",
    .method   = HTTP_GET,
    .handler  = status_get_handler,
    .user_ctx = NULL
};

static const httpd_uri_t capture_uri = {
    .uri      = "/capture",
    .method   = HTTP_GET,
    .handler  = camera_capture_handler,
    .user_ctx = NULL
};

static const httpd_uri_t stream_uri = {
    .uri      = "/stream",
    .method   = HTTP_GET,
    .handler  = camera_stream_handler,
    .user_ctx = NULL
};

void web_server_handler_task(void *pvParameters)
{
    while (1) {
        bool network_ready = !get_error_status(WIFI_ERROR) && !get_error_status(GOT_IP_ERROR);

        if (network_ready) {
            start_web_servers();
        } else {
            stop_web_servers();
        }

        vTaskDelay(pdMS_TO_TICKS(CHECK_PERIOD_MS));
    }
}

static void start_web_servers(void)
{
    // Sunucular yalnızca zaten açık değilse açılır
    if (s_control_server != NULL && s_stream_server != NULL) {
        return;
    }

    httpd_config_t control_config = HTTPD_DEFAULT_CONFIG();
    control_config.server_port = CONTROL_PORT;
    control_config.lru_purge_enable = true;

    // İki instance aynı kontrol (ctrl) portunu kullanamaz
    httpd_config_t stream_config = HTTPD_DEFAULT_CONFIG();
    stream_config.server_port = STREAM_PORT;
    stream_config.ctrl_port = control_config.ctrl_port + 1;
    stream_config.lru_purge_enable = true;

    bool ok = true;

    if (s_control_server == NULL) {
        if (httpd_start(&s_control_server, &control_config) == ESP_OK) {
            httpd_register_uri_handler(s_control_server, &index_uri);
            httpd_register_uri_handler(s_control_server, &status_uri);
            httpd_register_uri_handler(s_control_server, &capture_uri);
            ESP_LOGI(TAG, "Kontrol sunucusu başlatıldı (port %d)", CONTROL_PORT);
        } else {
            ESP_LOGE(TAG, "Kontrol sunucusu başlatılamadı (port %d)", CONTROL_PORT);
            s_control_server = NULL;
            ok = false;
        }
    }

    if (s_stream_server == NULL) {
        if (httpd_start(&s_stream_server, &stream_config) == ESP_OK) {
            httpd_register_uri_handler(s_stream_server, &stream_uri);
            ESP_LOGI(TAG, "Stream sunucusu başlatıldı (port %d)", STREAM_PORT);
        } else {
            ESP_LOGE(TAG, "Stream sunucusu başlatılamadı (port %d)", STREAM_PORT);
            s_stream_server = NULL;
            ok = false;
        }
    }

    // Başarısız olan sunucu bir sonraki kontrol periyodunda tekrar denenir
    if (ok) {
        clear_error(SERVER_ERROR);
    } else {
        raise_error(SERVER_ERROR);
    }
}

static void stop_web_servers(void)
{
    if (s_control_server) {
        httpd_stop(s_control_server);
        s_control_server = NULL;
        ESP_LOGW(TAG, "Kontrol sunucusu durduruldu");
    }
    if (s_stream_server) {
        httpd_stop(s_stream_server);
        s_stream_server = NULL;
        ESP_LOGW(TAG, "Stream sunucusu durduruldu");
    }
}
