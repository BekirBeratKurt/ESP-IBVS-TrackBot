#include "tracker.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_err.h"
#include "nvs.h"
#include "sdkconfig.h"

#include "../communicator/communicator.h"
#include "../communicator/topics.h"

#define TAG "Tracker"

#define TRACKER_PERIOD_MS       20                              // 50 Hz, servo PWM periyoduyla aynı
#define TRACKER_DT_S            (TRACKER_PERIOD_MS / 1000.0f)

// Mekanik limitler ve başlangıç açısı (actuator_control ile aynı Kconfig değerleri)
#define PAN_MIN_ANGLE           ((float)CONFIG_SERVO_PAN_MIN_ANGLE)
#define PAN_MAX_ANGLE           ((float)CONFIG_SERVO_PAN_MAX_ANGLE)
#define TILT_MIN_ANGLE          ((float)CONFIG_SERVO_TILT_MIN_ANGLE)    // en yukarı
#define TILT_MAX_ANGLE          ((float)CONFIG_SERVO_TILT_MAX_ANGLE)    // en aşağı
#define SERVO_HOME_ANGLE        ((float)CONFIG_SERVO_HOME_ANGLE)

#define MAX_SPEED_DEG_S         ((float)CONFIG_TRACKER_MAX_SPEED_DEG_S)
#define HOME_RETURN_SPEED_DEG_S ((float)CONFIG_TRACKER_HOME_RETURN_SPEED_DEG_S)
#define HOME_RETURN_DELAY_US    ((int64_t)CONFIG_TRACKER_HOME_RETURN_DELAY_MS * 1000)  // 0 = kapalı

// Bu süreden eski hata kullanılmaz: hız modunda eksen durur, PID'de I ve D terimi o örnekte atlanır
#define ERROR_STALE_US          (150 * 1000)
#define D_FILTER_TAU_S          0.05f   // türev teriminin alçak geçiren filtre zaman sabiti

#define DEADBAND_MAX            0.5f
#define FALLBACK_DEADBAND       0.03f

// Eksen yönleri: e > 0 iken açının değişim yönü
#ifdef CONFIG_TRACKER_PAN_INVERT
#define PAN_DIR                 1.0f
#else
#define PAN_DIR                 (-1.0f)     // ex > 0 (hedef sağda) → pan azalır (0° = sağ)
#endif
#ifdef CONFIG_TRACKER_TILT_INVERT
#define TILT_DIR                (-1.0f)
#else
#define TILT_DIR                1.0f        // ey > 0 (hedef aşağıda) → tilt artar (140° = aşağı)
#endif

#define NVS_NAMESPACE           "tracker"

#ifdef CONFIG_TRACKER_VELOCITY_CONTROL
// Hız tabanlı: PID çıktısı açı hızıdır (°/s)
#define CONTROL_MODE_NAME       "hız tabanlı"
#define NVS_GAINS_KEY           "gains_vel"
#define PID_OUTPUT_LIMIT        MAX_SPEED_DEG_S
#define CFG_PAN_KP              CONFIG_TRACKER_VEL_PAN_KP
#define CFG_PAN_KI              CONFIG_TRACKER_VEL_PAN_KI
#define CFG_PAN_KD              CONFIG_TRACKER_VEL_PAN_KD
#define CFG_TILT_KP             CONFIG_TRACKER_VEL_TILT_KP
#define CFG_TILT_KI             CONFIG_TRACKER_VEL_TILT_KI
#define CFG_TILT_KD             CONFIG_TRACKER_VEL_TILT_KD
#define FALLBACK_PAN_KP         40.0f
#define FALLBACK_TILT_KP        30.0f
#else
// Konum tabanlı: PID çıktısı açı farkıdır (°), her yeni E mesajında bir kez uygulanır
#define CONTROL_MODE_NAME       "konum tabanlı"
#define NVS_GAINS_KEY           "gains_pos"
#define PID_OUTPUT_LIMIT        90.0f       // bir karede en fazla düzeltme
#define CFG_PAN_KP              CONFIG_TRACKER_POS_PAN_KP
#define CFG_PAN_KI              CONFIG_TRACKER_POS_PAN_KI
#define CFG_PAN_KD              CONFIG_TRACKER_POS_PAN_KD
#define CFG_TILT_KP             CONFIG_TRACKER_POS_TILT_KP
#define CFG_TILT_KI             CONFIG_TRACKER_POS_TILT_KI
#define CFG_TILT_KD             CONFIG_TRACKER_POS_TILT_KD
#define FALLBACK_PAN_KP         15.0f
#define FALLBACK_TILT_KP        12.0f
#endif

typedef struct {
    const char *name;
    float dir;
    float min_angle;
    float max_angle;
    pid_gain_set_t gains;

    // PID durumu
    float integral;
    float prev_error;
    float d_filtered;
    bool has_prev;
    float u;                // son PID çıktısı (hız modunda °/s, konum modunda °)

    float output;           // servo_setpoint'e yazılan açı
    float target;           // output'un hız sınırıyla yaklaştığı hedef açı
} track_axis_t;

static track_axis_t s_pan = {
    .name = "Pan",
    .dir = PAN_DIR,
    .min_angle = PAN_MIN_ANGLE,
    .max_angle = PAN_MAX_ANGLE,
};

static track_axis_t s_tilt = {
    .name = "Tilt",
    .dir = TILT_DIR,
    .min_angle = TILT_MIN_ANGLE,
    .max_angle = TILT_MAX_ANGLE,
};

static control_mode_t s_mode = { .mode = CONTROL_MODE_TRACK };   // uart_comm ilk mesajı yayınlayana kadar
static bool s_target_visible = false;
static int64_t s_last_error_us = 0;     // PID'e son giren E mesajının zamanı (0 = yok)
static int64_t s_last_seen_us = 0;      // hedefin son görüldüğü an (başlangıca dönüş sayacı)
static bool s_returning_home = false;
static float s_deadband = FALLBACK_DEADBAND;
static pid_gains_t s_default_gains;     // Kconfig'den okunan varsayılanlar

static void tracker_init(void);
static void handle_mode_change(const control_mode_t *msg, int64_t now);
static void handle_tracking_error(const tracking_error_t *msg);
static void handle_pid_command(const pid_command_t *cmd);
static float update_targets(int64_t now);
static void set_targets(float pan, float tilt);
static void move_toward(track_axis_t *axis, float max_step);
static float pid_update(track_axis_t *axis, float error, float dt_s);
static void pid_reset_all(void);
static float clamp_axis(const track_axis_t *axis, float angle);
static void load_default_gains(void);
static void load_gains(void);
static void save_gains(void);
static void erase_saved_gains(void);
static void publish_gains(void);
static bool gain_set_valid(const pid_gain_set_t *g);
static float parse_config_float(const char *name, const char *str, float min, float max, float fallback);

void tracker_task(void *pvParameters)
{
    tracker_init();

    servo_setpoint_t published = { .pan_deg = NAN, .tilt_deg = NAN };   // ilk döngüde yayınlansın
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        int64_t now = esp_timer_get_time();

        control_mode_t mode_msg;
        if (orb_copy(control_mode_topic, &mode_msg)) {
            handle_mode_change(&mode_msg, now);
        }

        pid_command_t pid_cmd;
        if (orb_copy(pid_command_topic, &pid_cmd)) {
            handle_pid_command(&pid_cmd);
        }

        tracking_error_t error_msg;
        if (orb_copy(tracking_error_topic, &error_msg)) {
            handle_tracking_error(&error_msg);
        }

        float speed = update_targets(now);
        move_toward(&s_pan, speed * TRACKER_DT_S);
        move_toward(&s_tilt, speed * TRACKER_DT_S);

        if (s_pan.output != published.pan_deg || s_tilt.output != published.tilt_deg) {
            published.pan_deg = s_pan.output;
            published.tilt_deg = s_tilt.output;
            orb_publish(servo_setpoint_topic, &published);
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TRACKER_PERIOD_MS));
    }
}

static void tracker_init(void)
{
    s_deadband = parse_config_float("TRACKER_DEADBAND", CONFIG_TRACKER_DEADBAND, 0.0f, DEADBAND_MAX, FALLBACK_DEADBAND);
    load_default_gains();
    load_gains();
    publish_gains();

    // actuator_control servoları başlangıç açısında başlatır; tracker da oradan başlar
    s_pan.output = s_pan.target = clamp_axis(&s_pan, SERVO_HOME_ANGLE);
    s_tilt.output = s_tilt.target = clamp_axis(&s_tilt, SERVO_HOME_ANGLE);
    s_last_seen_us = esp_timer_get_time();

    ESP_LOGI(TAG, "Tracker hazır: %s kontrol, deadband %.3f, maks. hız %.0f °/s, "
             "başlangıca dönüş %d ms sonra %.0f °/s",
             CONTROL_MODE_NAME, s_deadband, MAX_SPEED_DEG_S,
             CONFIG_TRACKER_HOME_RETURN_DELAY_MS, HOME_RETURN_SPEED_DEG_S);
}

static void handle_mode_change(const control_mode_t *msg, int64_t now)
{
    control_mode_e prev = s_mode.mode;
    s_mode = *msg;

    if (msg->mode == prev) {
        return;     // örn. aynı modda yeni manuel açı
    }

    pid_reset_all();
    s_returning_home = false;

    // Takibe yeni geçildiyse başlangıca dönüş sayacı buradan başlar.
    // TIMEOUT → TRACK geçişinde sayaç sürer: süre hedefin son görüldüğü andan sayılır.
    if (msg->mode == CONTROL_MODE_TRACK && prev != CONTROL_MODE_TIMEOUT) {
        s_last_seen_us = now;
    }
}

static void handle_tracking_error(const tracking_error_t *msg)
{
    if (!msg->target_visible) {
        s_target_visible = false;
        pid_reset_all();
        return;
    }

    s_target_visible = true;
    s_last_seen_us = msg->timestamp_us;

    if (s_mode.mode != CONTROL_MODE_TRACK) {
        return;     // MANUAL / HOME / TIMEOUT'ta hata sadece kaydedilir
    }

    if (s_returning_home) {
        ESP_LOGI(TAG, "Hedef tekrar görüldü, takip devam ediyor");
        s_returning_home = false;
    }

    // dt: ardışık iki E mesajı arası. Önceki örnek yoksa ya da çok eskiyse
    // bu örnekte sadece P terimi çalışır (I ve D atlanır).
    float dt_s = 0.0f;
    if (s_last_error_us != 0) {
        int64_t dt_us = msg->timestamp_us - s_last_error_us;
        if (dt_us > 0 && dt_us <= ERROR_STALE_US) {
            dt_s = dt_us / 1e6f;
        }
    }
    s_last_error_us = msg->timestamp_us;

    s_pan.u = pid_update(&s_pan, msg->ex, dt_s);
    s_tilt.u = pid_update(&s_tilt, msg->ey, dt_s);

#ifdef CONFIG_TRACKER_POSITION_CONTROL
    // Konum tabanlı: hata bu kare için bir kez uygulanır, eksen yeni hedefe hız sınırıyla gider
    s_pan.target = clamp_axis(&s_pan, s_pan.output + s_pan.dir * s_pan.u);
    s_tilt.target = clamp_axis(&s_tilt, s_tilt.output + s_tilt.dir * s_tilt.u);
#endif
}

static void handle_pid_command(const pid_command_t *cmd)
{
    if (cmd->type == PID_COMMAND_RESET) {
        erase_saved_gains();
        s_pan.gains = s_default_gains.pan;
        s_tilt.gains = s_default_gains.tilt;
        ESP_LOGI(TAG, "Kazançlar Kconfig varsayılanlarına döndü");
    } else {
        track_axis_t *axis = (cmd->axis == PID_AXIS_TILT) ? &s_tilt : &s_pan;
        if (!gain_set_valid(&cmd->gains)) {
            ESP_LOGE(TAG, "%s: geçersiz kazanç, yok sayıldı", axis->name);
        } else {
            axis->gains = cmd->gains;
            ESP_LOGI(TAG, "%s kazançları: kp %.3f, ki %.3f, kd %.3f",
                     axis->name, axis->gains.kp, axis->gains.ki, axis->gains.kd);
            save_gains();
        }
    }

    pid_reset_all();
    publish_gains();    // uart_comm $OK,P cevabını bu yayını görünce verir
}

/**
 * Moda göre eksen hedeflerini belirler, kullanılacak hız sınırını (°/s) döner.
 */
static float update_targets(int64_t now)
{
    switch (s_mode.mode) {
        case CONTROL_MODE_MANUAL:
            set_targets(s_mode.manual_pan_deg, s_mode.manual_tilt_deg);
            return MAX_SPEED_DEG_S;

        case CONTROL_MODE_HOME:
            set_targets(SERVO_HOME_ANGLE, SERVO_HOME_ANGLE);
            return MAX_SPEED_DEG_S;

        case CONTROL_MODE_TRACK:
        case CONTROL_MODE_TIMEOUT:
        default:
            break;
    }

    if (s_mode.mode == CONTROL_MODE_TRACK && s_target_visible) {
#ifdef CONFIG_TRACKER_VELOCITY_CONTROL
        // Hız tabanlı: son hata tazeyse açı u·dt kadar ilerler, eskiyse eksen durur
        bool fresh = (s_last_error_us != 0) && (now - s_last_error_us) <= ERROR_STALE_US;
        s_pan.target = fresh ? clamp_axis(&s_pan, s_pan.output + s_pan.dir * s_pan.u * TRACKER_DT_S) : s_pan.output;
        s_tilt.target = fresh ? clamp_axis(&s_tilt, s_tilt.output + s_tilt.dir * s_tilt.u * TRACKER_DT_S) : s_tilt.output;
#endif
        // Konum tabanlı: hedef handle_tracking_error'da yeni karede belirlendi
        return MAX_SPEED_DEG_S;
    }

    // Hedef yok ($N) ya da TIMEOUT: belirli süre son konumda bekle, sonra başlangıca dön
    if (HOME_RETURN_DELAY_US > 0 && (now - s_last_seen_us) >= HOME_RETURN_DELAY_US) {
        if (!s_returning_home) {
            ESP_LOGI(TAG, "Hedef %d ms'dir görülmüyor, başlangıç konumuna dönülüyor",
                     CONFIG_TRACKER_HOME_RETURN_DELAY_MS);
            s_returning_home = true;
        }
        set_targets(SERVO_HOME_ANGLE, SERVO_HOME_ANGLE);
        return HOME_RETURN_SPEED_DEG_S;
    }

    s_pan.target = s_pan.output;
    s_tilt.target = s_tilt.output;
    return MAX_SPEED_DEG_S;
}

static void set_targets(float pan, float tilt)
{
    s_pan.target = clamp_axis(&s_pan, pan);
    s_tilt.target = clamp_axis(&s_tilt, tilt);
}

// Çıkışı hedefe en fazla max_step derece yaklaştırır (hız sınırı)
static void move_toward(track_axis_t *axis, float max_step)
{
    float diff = axis->target - axis->output;
    if (fabsf(diff) <= max_step) {
        axis->output = axis->target;
    } else {
        axis->output += copysignf(max_step, diff);
    }
    axis->output = clamp_axis(axis, axis->output);
}

/**
 * u = Kp·e + Ki·∫e·dt + Kd·de/dt
 * - Deadband içinde çıkış 0'dır (eksen hareket etmez), integral birikmez.
 * - dt = 0 ise (ilk örnek ya da eski veri) I ve D bu örnekte güncellenmez.
 * - Türev alçak geçiren filtreden geçirilir.
 * - Anti-windup: çıkış doymuşsa ya da eksen mekanik limite dayanmışsa integral o yönde birikmez.
 */
static float pid_update(track_axis_t *axis, float error, float dt_s)
{
    const pid_gain_set_t *g = &axis->gains;

    float d_term = 0.0f;
    if (dt_s > 0.0f && axis->has_prev) {
        float d_raw = (error - axis->prev_error) / dt_s;
        float alpha = dt_s / (D_FILTER_TAU_S + dt_s);
        axis->d_filtered += alpha * (d_raw - axis->d_filtered);
        d_term = g->kd * axis->d_filtered;
    }
    axis->prev_error = error;
    axis->has_prev = true;

    if (fabsf(error) < s_deadband) {
        return 0.0f;
    }

    float p_term = g->kp * error;

    if (dt_s > 0.0f && g->ki > 0.0f) {
        float candidate = axis->integral + error * dt_s;
        float u_candidate = p_term + g->ki * candidate + d_term;

        bool saturated = fabsf(u_candidate) > PID_OUTPUT_LIMIT && (u_candidate * error) > 0.0f;
        float move = axis->dir * u_candidate;
        bool at_limit = (axis->output >= axis->max_angle && move > 0.0f) ||
                        (axis->output <= axis->min_angle && move < 0.0f);
        if (!saturated && !at_limit) {
            axis->integral = candidate;
        }
    }

    float u = p_term + g->ki * axis->integral + d_term;
    if (u > PID_OUTPUT_LIMIT) u = PID_OUTPUT_LIMIT;
    if (u < -PID_OUTPUT_LIMIT) u = -PID_OUTPUT_LIMIT;
    return u;
}

static void pid_reset_all(void)
{
    track_axis_t *axes[] = { &s_pan, &s_tilt };
    for (int i = 0; i < 2; i++) {
        axes[i]->integral = 0.0f;
        axes[i]->prev_error = 0.0f;
        axes[i]->d_filtered = 0.0f;
        axes[i]->has_prev = false;
        axes[i]->u = 0.0f;
    }
    s_last_error_us = 0;
}

static float clamp_axis(const track_axis_t *axis, float angle)
{
    if (angle < axis->min_angle) return axis->min_angle;
    if (angle > axis->max_angle) return axis->max_angle;
    return angle;
}

static void load_default_gains(void)
{
    s_default_gains.pan.kp  = parse_config_float("PAN_KP",  CFG_PAN_KP,  0.0f, PID_GAIN_MAX, FALLBACK_PAN_KP);
    s_default_gains.pan.ki  = parse_config_float("PAN_KI",  CFG_PAN_KI,  0.0f, PID_GAIN_MAX, 0.0f);
    s_default_gains.pan.kd  = parse_config_float("PAN_KD",  CFG_PAN_KD,  0.0f, PID_GAIN_MAX, 0.0f);
    s_default_gains.tilt.kp = parse_config_float("TILT_KP", CFG_TILT_KP, 0.0f, PID_GAIN_MAX, FALLBACK_TILT_KP);
    s_default_gains.tilt.ki = parse_config_float("TILT_KI", CFG_TILT_KI, 0.0f, PID_GAIN_MAX, 0.0f);
    s_default_gains.tilt.kd = parse_config_float("TILT_KD", CFG_TILT_KD, 0.0f, PID_GAIN_MAX, 0.0f);
}

// NVS'de geçerli bir kayıt varsa onu, yoksa Kconfig varsayılanlarını yükler
static void load_gains(void)
{
    pid_gains_t saved;
    size_t size = sizeof(saved);
    bool loaded = false;

    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) == ESP_OK) {
        esp_err_t err = nvs_get_blob(handle, NVS_GAINS_KEY, &saved, &size);
        nvs_close(handle);
        if (err == ESP_OK && size == sizeof(saved) &&
            gain_set_valid(&saved.pan) && gain_set_valid(&saved.tilt)) {
            loaded = true;
        } else if (err != ESP_ERR_NVS_NOT_FOUND) {
            ESP_LOGW(TAG, "NVS'deki kazanç kaydı geçersiz, Kconfig varsayılanları kullanılıyor");
        }
    }

    const pid_gains_t *gains = loaded ? &saved : &s_default_gains;
    s_pan.gains = gains->pan;
    s_tilt.gains = gains->tilt;

    ESP_LOGI(TAG, "Kazançlar (%s): pan kp %.3f ki %.3f kd %.3f | tilt kp %.3f ki %.3f kd %.3f",
             loaded ? "NVS kaydı" : "Kconfig varsayılanı",
             s_pan.gains.kp, s_pan.gains.ki, s_pan.gains.kd,
             s_tilt.gains.kp, s_tilt.gains.ki, s_tilt.gains.kd);
}

static void save_gains(void)
{
    pid_gains_t gains = { .pan = s_pan.gains, .tilt = s_tilt.gains };

    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err == ESP_OK) {
        err = nvs_set_blob(handle, NVS_GAINS_KEY, &gains, sizeof(gains));
        if (err == ESP_OK) {
            err = nvs_commit(handle);
        }
        nvs_close(handle);
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Kazançlar NVS'ye kaydedilemedi: %s (değerler reset'e kadar geçerli)", esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "Kazançlar NVS'ye kaydedildi");
    }
}

static void erase_saved_gains(void)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err == ESP_OK) {
        err = nvs_erase_key(handle, NVS_GAINS_KEY);
        if (err == ESP_ERR_NVS_NOT_FOUND) {
            err = ESP_OK;   // zaten kayıt yok
        }
        if (err == ESP_OK) {
            err = nvs_commit(handle);
        }
        nvs_close(handle);
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS kazanç kaydı silinemedi: %s", esp_err_to_name(err));
    }
}

static void publish_gains(void)
{
    pid_gains_t gains = { .pan = s_pan.gains, .tilt = s_tilt.gains };
    orb_publish(pid_gains_topic, &gains);
}

static bool gain_set_valid(const pid_gain_set_t *g)
{
    const float values[] = { g->kp, g->ki, g->kd };
    for (int i = 0; i < 3; i++) {
        if (!isfinite(values[i]) || values[i] < 0.0f || values[i] > PID_GAIN_MAX) {
            return false;
        }
    }
    return true;
}

/**
 * Kconfig'deki metin değeri sayıya çevirir. Geçersizse ya da aralık dışındaysa
 * log'a hata yazar ve fallback değerini döner.
 */
static float parse_config_float(const char *name, const char *str, float min, float max, float fallback)
{
    char *end = NULL;
    float value = strtof(str, &end);
    if (end == str || *end != '\0' || !isfinite(value) || value < min || value > max) {
        ESP_LOGE(TAG, "Kconfig %s = \"%s\" geçersiz (%.3g - %.3g olmalı), %.3f kullanılıyor",
                 name, str, min, max, fallback);
        return fallback;
    }
    return value;
}
