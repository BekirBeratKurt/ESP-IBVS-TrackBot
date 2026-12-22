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
#define PID_COMMAND_TOPIC    "pid_command"
#define PID_GAINS_TOPIC      "pid_gains"

// TOPICS
extern orb_topic_t *servo_setpoint_topic;   // tracker → actuator_control (servolara giden tek yol)
extern orb_topic_t *servo_state_topic;      // actuator_control → uart_comm ($ST durum mesajı)
extern orb_topic_t *tracking_error_topic;   // uart_comm → tracker
extern orb_topic_t *control_mode_topic;     // uart_comm → tracker
extern orb_topic_t *pid_command_topic;      // uart_comm → tracker ($P ayarla / sıfırla)
extern orb_topic_t *pid_gains_topic;        // tracker → uart_comm (geçerli kazançlar; $P cevabı)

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

// Tek eksenin PID kazançları. Birimler kontrol moduna bağlıdır (PLAN.md §7).
// Her kazanç 0 ile PID_GAIN_MAX arasında olmalıdır.
#define PID_GAIN_MAX 1000.0f

typedef struct {
    float kp;
    float ki;
    float kd;
} pid_gain_set_t;

typedef enum {
    PID_AXIS_PAN  = 0,  // $P,X
    PID_AXIS_TILT = 1,  // $P,Y
} pid_axis_e;

typedef enum {
    PID_COMMAND_SET   = 0,  // bir eksenin kazançlarını ayarla ve NVS'ye kaydet
    PID_COMMAND_RESET = 1,  // NVS kaydını sil, Kconfig varsayılanlarına dön
} pid_command_type_e;

typedef struct {
    pid_command_type_e type;
    pid_axis_e axis;            // sadece PID_COMMAND_SET için anlamlı
    pid_gain_set_t gains;       // sadece PID_COMMAND_SET için anlamlı
} pid_command_t;

// Aktif kontrol modunun geçerli kazançları. Açılışta ve her pid_command işlendikten sonra yayınlanır.
typedef struct {
    pid_gain_set_t pan;
    pid_gain_set_t tilt;
} pid_gains_t;
