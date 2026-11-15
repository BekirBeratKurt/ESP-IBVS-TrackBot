#include "camera_driver.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_camera.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_err.h"
#include "sdkconfig.h"

#include "../device_state_tracker/device_state_tracker.h"

#define TAG "CameraDriver"

// ESP32-CAM AI-Thinker kartı için pin atamaları
#define PWDN_GPIO_NUM   32
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM   0
#define SIOD_GPIO_NUM   26
#define SIOC_GPIO_NUM   27

#define Y9_GPIO_NUM     35
#define Y8_GPIO_NUM     34
#define Y7_GPIO_NUM     39
#define Y6_GPIO_NUM     36
#define Y5_GPIO_NUM     21
#define Y4_GPIO_NUM     19
#define Y3_GPIO_NUM     18
#define Y2_GPIO_NUM     5
#define VSYNC_GPIO_NUM  25
#define HREF_GPIO_NUM   23
#define PCLK_GPIO_NUM   22

#define CAMERA_XCLK_FREQ_HZ     20000000
#define CAMERA_JPEG_QUALITY     CONFIG_CAMERA_JPEG_QUALITY
#define CAMERA_FB_COUNT         2           // 2 buffer: biri gönderilirken diğeri doldurulur

#define FPS_LOG_PERIOD_US       (5 * 1000 * 1000)   // stream FPS'inin log'a yazılma periyodu

// Kapalı bool Kconfig ayarları sdkconfig.h'de hiç tanımlanmaz; 0/1'e çevrilir
#ifdef CONFIG_CAMERA_VFLIP
    #define CAMERA_VFLIP    1
#else
    #define CAMERA_VFLIP    0
#endif

#ifdef CONFIG_CAMERA_HMIRROR
    #define CAMERA_HMIRROR  1
#else
    #define CAMERA_HMIRROR  0
#endif

#if CONFIG_CAMERA_FRAME_SIZE_QQVGA
    #define CAMERA_FRAME_SIZE       FRAMESIZE_QQVGA
    #define CAMERA_FRAME_SIZE_NAME  "QQVGA"
#elif CONFIG_CAMERA_FRAME_SIZE_HVGA
    #define CAMERA_FRAME_SIZE       FRAMESIZE_HVGA
    #define CAMERA_FRAME_SIZE_NAME  "HVGA"
#elif CONFIG_CAMERA_FRAME_SIZE_VGA
    #define CAMERA_FRAME_SIZE       FRAMESIZE_VGA
    #define CAMERA_FRAME_SIZE_NAME  "VGA"
#elif CONFIG_CAMERA_FRAME_SIZE_SVGA
    #define CAMERA_FRAME_SIZE       FRAMESIZE_SVGA
    #define CAMERA_FRAME_SIZE_NAME  "SVGA"
#else
    #define CAMERA_FRAME_SIZE       FRAMESIZE_QVGA
    #define CAMERA_FRAME_SIZE_NAME  "QVGA"
#endif

#define PART_BOUNDARY "123456789000000000000987654321"
static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static float s_stream_fps = 0.0f;

static camera_config_t camera_config = {
    .pin_pwdn = PWDN_GPIO_NUM,
    .pin_reset = RESET_GPIO_NUM,
    .pin_xclk = XCLK_GPIO_NUM,
    .pin_sccb_sda = SIOD_GPIO_NUM,
    .pin_sccb_scl = SIOC_GPIO_NUM,
    .sccb_i2c_port = -1,

    .pin_d7 = Y9_GPIO_NUM,
    .pin_d6 = Y8_GPIO_NUM,
    .pin_d5 = Y7_GPIO_NUM,
    .pin_d4 = Y6_GPIO_NUM,
    .pin_d3 = Y5_GPIO_NUM,
    .pin_d2 = Y4_GPIO_NUM,
    .pin_d1 = Y3_GPIO_NUM,
    .pin_d0 = Y2_GPIO_NUM,
    .pin_vsync = VSYNC_GPIO_NUM,
    .pin_href = HREF_GPIO_NUM,
    .pin_pclk = PCLK_GPIO_NUM,

    // XCLK, LEDC timer0 / channel0'ı kullanır (stream LED'i timer1 / channel1'de)
    .xclk_freq_hz = CAMERA_XCLK_FREQ_HZ,
    .ledc_timer = LEDC_TIMER_0,
    .ledc_channel = LEDC_CHANNEL_0,

    .pixel_format = PIXFORMAT_JPEG,
    .frame_size = CAMERA_FRAME_SIZE,
    .jpeg_quality = CAMERA_JPEG_QUALITY,
    .fb_count = CAMERA_FB_COUNT,
    .fb_location = CAMERA_FB_IN_PSRAM,
    // Takipte eski kare işe yaramaz; her zaman en güncel kare alınır
    .grab_mode = CAMERA_GRAB_LATEST,
};

esp_err_t camera_init(void)
{
    esp_err_t err = esp_camera_init(&camera_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Kamera başlatılamadı: %s (0x%x). PSRAM açık mı, flex kablo takılı mı?",
                 esp_err_to_name(err), err);
        raise_error(CAMERA_INIT_ERROR);
        return err;
    }

    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor != NULL) {
        sensor->set_vflip(sensor, CAMERA_VFLIP);
        sensor->set_hmirror(sensor, CAMERA_HMIRROR);
    }

    clear_error(CAMERA_INIT_ERROR);
    ESP_LOGI(TAG, "Kamera başlatıldı (%s, JPEG kalite %d)", CAMERA_FRAME_SIZE_NAME, CAMERA_JPEG_QUALITY);
    return ESP_OK;
}

esp_err_t camera_stream_handler(httpd_req_t *req)
{
    if (get_error_status(CAMERA_INIT_ERROR)) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Camera not initialized");
        return ESP_FAIL;
    }

    esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
    if (res != ESP_OK) {
        return res;
    }
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    ESP_LOGI(TAG, "Stream istemcisi bağlandı");
    set_streaming_state(true);

    char part_buf[64];
    uint32_t frame_count = 0;
    int64_t fps_window_start = esp_timer_get_time();

    while (true) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (fb == NULL) {
            ESP_LOGE(TAG, "Kare yakalanamadı");
            res = ESP_FAIL;
            break;
        }

        res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
        if (res == ESP_OK) {
            size_t hlen = snprintf(part_buf, sizeof(part_buf), STREAM_PART, (unsigned int)fb->len);
            res = httpd_resp_send_chunk(req, part_buf, hlen);
        }
        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
        }

        esp_camera_fb_return(fb);

        if (res != ESP_OK) {
            // İstemci bağlantıyı kapattığında gönderim hata verir; normal çıkış yolu budur
            break;
        }

        // FPS ölçümü
        frame_count++;
        int64_t now = esp_timer_get_time();
        int64_t elapsed = now - fps_window_start;
        if (elapsed >= FPS_LOG_PERIOD_US) {
            s_stream_fps = (float)frame_count * 1000000.0f / (float)elapsed;
            ESP_LOGI(TAG, "Stream: %.1f FPS", s_stream_fps);
            frame_count = 0;
            fps_window_start = now;
        }
    }

    set_streaming_state(false);
    s_stream_fps = 0.0f;
    ESP_LOGI(TAG, "Stream istemcisi ayrıldı");
    return res;
}

esp_err_t camera_capture_handler(httpd_req_t *req)
{
    if (get_error_status(CAMERA_INIT_ERROR)) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Camera not initialized");
        return ESP_FAIL;
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (fb == NULL) {
        ESP_LOGE(TAG, "Kare yakalanamadı");
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.jpg");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    esp_err_t res = httpd_resp_send(req, (const char *)fb->buf, fb->len);

    esp_camera_fb_return(fb);
    return res;
}

float camera_get_stream_fps(void)
{
    return s_stream_fps;
}

const char *camera_get_frame_size_name(void)
{
    return CAMERA_FRAME_SIZE_NAME;
}
