#pragma once
#include <stdio.h>

/**
 * @brief Pan / tilt servolarını süren task.
 *        MCPWM'i başlatır, servoları başlangıç açısına (düz ileri) götürür ve
 *        servo_setpoint topic'inden gelen hedef açıları mekanik limitlere göre
 *        sınırlayarak uygular. Init hataları PAN_SERVO_INIT_ERROR /
 *        TILT_SERVO_INIT_ERROR ile bildirilir.
 *        CONFIG_SERVO_SWEEP_TEST açıksa topic yerine tarama test hareketini uygular.
 */
void actuator_task(void *pvParameters);
