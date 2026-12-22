/**
 * @file topics.h
 * @brief İletişim katmanında kullanılan topic isimlerini, handle'larını ve veri tiplerini tanımlar.
 *        Her topic'in yanına "yayınlayan → okuyan" yorumu yazılır.
 */
#pragma once
#include "communicator.h"

// TOPIC İSİMLERİ
#define SERVO_SETPOINT_TOPIC "servo_setpoint"

// TOPICS
extern orb_topic_t *servo_setpoint_topic;   // tracker (şimdilik yok) → actuator_control

// TYPES

// Servo hedef açıları (derece). actuator_control mekanik limitlere göre sınırlar.
typedef struct {
    float pan_deg;
    float tilt_deg;
} servo_setpoint_t;
