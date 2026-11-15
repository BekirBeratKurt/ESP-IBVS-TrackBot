#pragma once
#include <stdio.h>
#include "esp_err.h"
#include "esp_http_server.h"

/**
 * @brief OV2640 kamerayı AI-Thinker pinleriyle başlatır (JPEG, frame buffer'lar PSRAM'de).
 *        Başarısız olursa CAMERA_INIT_ERROR kaldırılır.
 * @return ESP_OK ya da esp_camera_init hata kodu
 */
esp_err_t camera_init(void);

/**
 * @brief MJPEG stream handler'ı (multipart/x-mixed-replace). İstemci bağlı kaldığı sürece kare gönderir.
 *        Stream süresince device_state'teki streaming bayrağını (beyaz LED) açık tutar.
 */
esp_err_t camera_stream_handler(httpd_req_t *req);

/**
 * @brief Tek bir JPEG kare döner (debug / snapshot).
 */
esp_err_t camera_capture_handler(httpd_req_t *req);

/**
 * @brief Aktif stream'in son ölçülen FPS değerini döner (stream yoksa 0).
 */
float camera_get_stream_fps(void);

/**
 * @brief Seçili çözünürlüğün adını döner (örn. "QVGA").
 */
const char *camera_get_frame_size_name(void);
