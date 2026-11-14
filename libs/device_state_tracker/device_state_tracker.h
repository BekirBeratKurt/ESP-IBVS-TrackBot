#pragma once

#include <stdbool.h>
#include <stdint.h>

/**
 * Cihazın kritik hata durumları. Her hata tek bir bittir, böylece aynı anda
 * birden fazla hata tek bir uint8_t değişkende tutulabilir.
 * Örn: WIFI_ERROR | CAMERA_INIT_ERROR = 0x09
 *
 * LED karşılıkları (ayrıntı: PLAN.md §5):
 *  LED_VIDEO : CAMERA_INIT (sürekli) > WIFI (hızlı) > GOT_IP (çift flaş) > SERVER (yavaş)
 *  LED_COMM  : UART_INIT (sürekli)
 *  LED_ACT   : PAN + TILT (sürekli), PAN (hızlı), TILT (yavaş)
 */
typedef enum {
    NO_ERROR              = 0x00,
    WIFI_ERROR            = 0x01,   // Wi-Fi bağlantısı yok / koptu
    GOT_IP_ERROR          = 0x02,   // Bağlı ama IP alınamadı
    SERVER_ERROR          = 0x04,   // HTTP server(lar) başlatılamadı
    CAMERA_INIT_ERROR     = 0x08,   // Kamera init başarısız (PSRAM yok dahil)
    UART_INIT_ERROR       = 0x10,   // UART driver kurulamadı
    PAN_SERVO_INIT_ERROR  = 0x20,   // Pan servo MCPWM init başarısız
    TILT_SERVO_INIT_ERROR = 0x40,   // Tilt servo MCPWM init başarısız
    // 0x80                           rezerve
} device_error_t;

/**
 * Hata olmayan durum bilgileri. Bitmask'e değil bu yapıya yazılır.
 */
typedef struct {
    bool streaming;     // En az bir istemci /stream'e bağlı ve kare gönderiliyor
} device_state_t;

extern device_state_t *device_state;

/**
 * @brief Durum LED'lerini hata bitmask'ine göre süren task. Her zaman ilk başlatılan task'tır.
 *        Açılışta lamba testi yapar (tüm hata LED'leri ~300 ms yanar).
 */
void device_state_tracker_task(void *pvParameters);

/**
 * @brief Belirtilen hata bit(ler)ini kaldırır.
 */
void raise_error(device_error_t error);

/**
 * @brief Belirtilen hata bit(ler)ini temizler.
 */
void clear_error(device_error_t error);

/**
 * @brief Belirtilen hata bitinin aktif olup olmadığını döner.
 */
bool get_error_status(device_error_t error);

/**
 * @brief Tüm hata bitmask'ini döner (haberleşme hattıyla PC'ye göndermek için).
 */
uint8_t get_error_mask(void);

/**
 * @brief Stream durumunu ayarlar. Stream LED'i bu bayrağa göre yanar/söner.
 */
void set_streaming_state(bool streaming);
