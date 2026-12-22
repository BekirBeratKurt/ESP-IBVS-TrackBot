#pragma once
#include <stdio.h>

/**
 * @brief Takip / kontrol task'ı (PLAN.md §7). 50 Hz'te çalışır.
 *        control_mode, tracking_error ve pid_command topic'lerini okur;
 *        PID (hız ya da konum tabanlı, Kconfig'den seçilir), hız sınırı, hedef
 *        kaybında bekleme ve başlangıca dönüş mantığını uygular.
 *        servo_setpoint topic'ine yazan tek modüldür.
 *        PID kazançlarını NVS'den yükler / kaydeder ve geçerli kazançları
 *        pid_gains topic'ine yayınlar. NVS, task başlamadan önce başlatılmış olmalıdır.
 */
void tracker_task(void *pvParameters);
