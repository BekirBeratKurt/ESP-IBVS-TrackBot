#pragma once

/**
 * @brief Wi-Fi/IP durumuna göre HTTP sunucularını başlatan/durduran task.
 *        Kontrol sunucusu (/, /capture, /status) ve stream sunucusu (/stream) ayrı portlarda çalışır.
 *        Sunucular başlatılamazsa SERVER_ERROR kaldırılır.
 */
void web_server_handler_task(void *pvParameters);
