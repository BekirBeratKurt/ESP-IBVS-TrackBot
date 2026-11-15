#pragma once
#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Wi-Fi'ı STA modunda başlatır ve bağlantıyı arka planda kurar (bloklamaz).
 *        Bağlantı ve IP durumu WIFI_ERROR / GOT_IP_ERROR bitleriyle device_state_tracker'a yazılır.
 *        NVS, bu fonksiyondan önce başlatılmış olmalıdır.
 */
void wifi_start(void);

/**
 * @brief Cihazın aldığı IP adresini string olarak döner.
 * @return IP adresi (örn. "192.168.1.42"), IP yoksa boş string
 */
const char *wifi_get_ip(void);

/**
 * @brief Bağlı olunan erişim noktasının sinyal gücünü döner.
 * @return RSSI (dBm), bağlı değilse 0
 */
int8_t wifi_get_rssi(void);
