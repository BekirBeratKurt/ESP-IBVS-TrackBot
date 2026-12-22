#pragma once
#include <stdio.h>

/**
 * @brief PC ile UART0 üzerinden haberleşen task (protokol: PLAN.md §6).
 *        Gelen satırları ayrıştırır ve tracking_error / control_mode / pid_command topic'lerine yazar,
 *        takip modunda timeout'u kontrol eder ve $ST durum mesajlarını gönderir.
 *        UART driver kurulamazsa UART_INIT_ERROR kaldırılır.
 */
void uart_comm_task(void *pvParameters);
