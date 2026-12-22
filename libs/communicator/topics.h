/**
 * @file topics.h
 * @brief İletişim katmanında kullanılan topic isimlerini, handle'larını ve veri tiplerini tanımlar.
 *        Her topic'in yanına "yayınlayan → okuyan" yorumu yazılır.
 */
#pragma once
#include "communicator.h"

#include <stdbool.h>
#include <stdint.h>

// TOPIC İSİMLERİ
#define SERVO_SETPOINT_TOPIC "servo_setpoint"
#define SERVO_STATE_TOPIC    "servo_state"
#define TRACKING_ERROR_TOPIC "tracking_error"
#define CONTROL_MODE_TOPIC   "control_mode"

// TOPICS
extern orb_topic_t *servo_setpoint_topic;   // uart_comm (geçici, A/H komutları) / tracker (Adım 5) → actuator_control
extern orb_topic_t *servo_state_topic;      // actuator_control → uart_comm ($ST durum mesajı)
extern orb_topic_t *tracking_error_topic;   // uart_comm → tracker (Adım 5)
extern orb_topic_t *control_mode_topic;     // uart_comm → tracker (Adım 5)

// TYPES

// Servo hedef açıları (derece). actuator_control mekanik limitlere göre sınırlar.
typedef struct {
    float pan_deg;
    float tilt_deg;
} servo_setpoint_t;

// Servoların o an uygulanan (limitlere kırpılmış) açıları (derece)
typedef struct {
    float pan_deg;
    float tilt_deg;
} servo_state_t;

// PC'den gelen normalize hedef hatası. ex: +1 = en sağ, ey: +1 = en alt
typedef struct {
    float ex;
    float ey;
    bool target_visible;    // false: PC "hedef yok" ($N) bildirdi
    int64_t timestamp_us;   // mesajın alındığı an (esp_timer_get_time)
} tracking_error_t;

// Kontrol modu. Değerler $ST mesajındaki mod alanıyla aynıdır.
typedef enum {
    CONTROL_MODE_MANUAL  = 0,   // $A ile verilen sabit açı
    CONTROL_MODE_TRACK   = 1,   // PC'den gelen hataya göre takip
    CONTROL_MODE_HOME    = 2,   // başlangıç konumu
    CONTROL_MODE_TIMEOUT = 3,   // takip modunda PC'den mesaj gelmiyor, servolar son konumda
} control_mode_e;

typedef struct {
    control_mode_e mode;
    float manual_pan_deg;   // sadece CONTROL_MODE_MANUAL için anlamlı
    float manual_tilt_deg;
} control_mode_t;
