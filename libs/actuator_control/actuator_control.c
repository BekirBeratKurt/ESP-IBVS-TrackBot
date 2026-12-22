#include "actuator_control.h"
#include <stdbool.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/mcpwm_prelude.h"
#include "esp_log.h"
#include "esp_err.h"
#include "sdkconfig.h"

#include "../device_state_tracker/device_state_tracker.h"
#include "../communicator/communicator.h"
#include "../communicator/topics.h"

#define TAG "ActuatorControl"

#define SERVO_PAN_PIN           CONFIG_SERVO_PAN_PIN
#define SERVO_TILT_PIN          CONFIG_SERVO_TILT_PIN
#define SERVO_MIN_PULSE_US      CONFIG_SERVO_MIN_PULSE_US       // 0 derece
#define SERVO_MAX_PULSE_US      CONFIG_SERVO_MAX_PULSE_US       // 180 derece
#define SERVO_FULL_SCALE_DEG    180.0f                          // pulse aralığının karşılık geldiği açı

#define PAN_MIN_ANGLE           ((float)CONFIG_SERVO_PAN_MIN_ANGLE)
#define PAN_MAX_ANGLE           ((float)CONFIG_SERVO_PAN_MAX_ANGLE)
#define TILT_MIN_ANGLE          ((float)CONFIG_SERVO_TILT_MIN_ANGLE)    // en yukarı
#define TILT_MAX_ANGLE          ((float)CONFIG_SERVO_TILT_MAX_ANGLE)    // en aşağı
#define SERVO_HOME_ANGLE        ((float)CONFIG_SERVO_HOME_ANGLE)        // düz ileri

// MCPWM: 1 MHz çözünürlükte 1 tick = 1 us, 20000 tick = 20 ms (50 Hz)
#define SERVO_TIMER_RESOLUTION_HZ   1000000
#define SERVO_PWM_PERIOD_TICKS      20000
#define SERVO_MCPWM_GROUP           0

#define ACTUATOR_PERIOD_MS      20      // servo PWM periyoduyla aynı; daha sık güncellemenin faydası yok

// Sweep test ayarları
#define SWEEP_SPEED_DEG_PER_S   45.0f   // yavaş hareket: uç noktalarda vızıltıyı duymak için
#define SWEEP_HOLD_MS           1500    // her hedefte bekleme süresi

typedef struct {
    const char *name;
    int gpio;
    float min_angle;
    float max_angle;
    device_error_t init_error;
    mcpwm_cmpr_handle_t comparator;
    mcpwm_gen_handle_t generator;
    bool ready;
    float angle;                // son uygulanan açı
} servo_axis_t;

static servo_axis_t s_pan = {
    .name = "Pan",
    .gpio = SERVO_PAN_PIN,
    .min_angle = PAN_MIN_ANGLE,
    .max_angle = PAN_MAX_ANGLE,
    .init_error = PAN_SERVO_INIT_ERROR,
};

static servo_axis_t s_tilt = {
    .name = "Tilt",
    .gpio = SERVO_TILT_PIN,
    .min_angle = TILT_MIN_ANGLE,
    .max_angle = TILT_MAX_ANGLE,
    .init_error = TILT_SERVO_INIT_ERROR,
};

static mcpwm_timer_handle_t s_timer = NULL;
static mcpwm_oper_handle_t s_operator = NULL;

static esp_err_t actuator_init(void);
static esp_err_t servo_axis_init(servo_axis_t *axis);
static void servo_set_angle(servo_axis_t *axis, float angle);
static float clamp_angle(const servo_axis_t *axis, float angle);
static uint32_t angle_to_pulse_us(float angle);
#if CONFIG_SERVO_SWEEP_TEST
static void sweep_step(float *pan_target, float *tilt_target);
#endif

void actuator_task(void *pvParameters)
{
    if (actuator_init() != ESP_OK) {
        ESP_LOGE(TAG, "Hiçbir servo başlatılamadı, actuator_task sonlandırılıyor.");
        vTaskDelete(NULL);
        return;
    }

    float pan_target = SERVO_HOME_ANGLE;
    float tilt_target = SERVO_HOME_ANGLE;

    // Uygulanan açılar değiştiğinde servo_state yayınlanır (ilk değer de yayınlansın diye NAN)
    servo_state_t published_state = { .pan_deg = NAN, .tilt_deg = NAN };

#if CONFIG_SERVO_SWEEP_TEST
    ESP_LOGW(TAG, "SWEEP TEST MODU AÇIK: servo_setpoint topic'i dikkate alınmıyor");
#endif

    while (1) {
#if CONFIG_SERVO_SWEEP_TEST
        sweep_step(&pan_target, &tilt_target);
#else
        servo_setpoint_t setpoint;
        if (orb_copy(servo_setpoint_topic, &setpoint)) {
            pan_target = setpoint.pan_deg;
            tilt_target = setpoint.tilt_deg;
        }
#endif
        servo_set_angle(&s_pan, pan_target);
        servo_set_angle(&s_tilt, tilt_target);

        if (s_pan.angle != published_state.pan_deg || s_tilt.angle != published_state.tilt_deg) {
            published_state.pan_deg = s_pan.angle;
            published_state.tilt_deg = s_tilt.angle;
            orb_publish(servo_state_topic, &published_state);
        }

        vTaskDelay(pdMS_TO_TICKS(ACTUATOR_PERIOD_MS));
    }
}

/**
 * Tek bir MCPWM timer + operator iki servoyu da sürer (aynı 50 Hz periyot).
 * Her servo kendi comparator + generator çiftine sahiptir, böylece bir servonun
 * init hatası diğerini etkilemez.
 */
static esp_err_t actuator_init(void)
{
    const device_error_t both_errors = (device_error_t)(PAN_SERVO_INIT_ERROR | TILT_SERVO_INIT_ERROR);

    if (SERVO_MIN_PULSE_US >= SERVO_MAX_PULSE_US) {
        ESP_LOGE(TAG, "Geçersiz pulse aralığı: min %d us >= max %d us", SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
        raise_error(both_errors);
        return ESP_ERR_INVALID_ARG;
    }

    mcpwm_timer_config_t timer_config = {
        .group_id = SERVO_MCPWM_GROUP,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = SERVO_TIMER_RESOLUTION_HZ,
        .period_ticks = SERVO_PWM_PERIOD_TICKS,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    };
    esp_err_t err = mcpwm_new_timer(&timer_config, &s_timer);
    if (err == ESP_OK) {
        mcpwm_operator_config_t operator_config = {
            .group_id = SERVO_MCPWM_GROUP,
        };
        err = mcpwm_new_operator(&operator_config, &s_operator);
    }
    if (err == ESP_OK) {
        err = mcpwm_operator_connect_timer(s_operator, s_timer);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "MCPWM timer/operator başlatılamadı: %s", esp_err_to_name(err));
        raise_error(both_errors);
        return err;
    }

    // Comparator'lar timer başlamadan önce başlangıç açısına ayarlanır;
    // böylece ilk pulse'tan itibaren servolar düz ileri bakar.
    bool pan_ok = (servo_axis_init(&s_pan) == ESP_OK);
    bool tilt_ok = (servo_axis_init(&s_tilt) == ESP_OK);
    if (!pan_ok && !tilt_ok) {
        return ESP_FAIL;
    }

    err = mcpwm_timer_enable(s_timer);
    if (err == ESP_OK) {
        err = mcpwm_timer_start_stop(s_timer, MCPWM_TIMER_START_NO_STOP);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "MCPWM timer çalıştırılamadı: %s", esp_err_to_name(err));
        s_pan.ready = false;
        s_tilt.ready = false;
        raise_error(both_errors);
        return err;
    }

    ESP_LOGI(TAG, "Servolar başlatıldı (pulse %d-%d us, pan %.0f-%.0f°, tilt %.0f-%.0f°, başlangıç %.0f°)",
             SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US,
             PAN_MIN_ANGLE, PAN_MAX_ANGLE, TILT_MIN_ANGLE, TILT_MAX_ANGLE, SERVO_HOME_ANGLE);
    return ESP_OK;
}

static esp_err_t servo_axis_init(servo_axis_t *axis)
{
    if (axis->min_angle >= axis->max_angle) {
        ESP_LOGE(TAG, "%s: geçersiz açı limitleri (%.0f >= %.0f)", axis->name, axis->min_angle, axis->max_angle);
        raise_error(axis->init_error);
        return ESP_ERR_INVALID_ARG;
    }

    // Compare değeri timer sıfırdayken güncellenir; periyot ortasında değişip
    // bozuk (yarım) pulse oluşmasını engeller.
    mcpwm_comparator_config_t comparator_config = {
        .flags.update_cmp_on_tez = true,
    };
    esp_err_t err = mcpwm_new_comparator(s_operator, &comparator_config, &axis->comparator);

    float home = clamp_angle(axis, SERVO_HOME_ANGLE);
    if (err == ESP_OK) {
        err = mcpwm_comparator_set_compare_value(axis->comparator, angle_to_pulse_us(home));
    }
    if (err == ESP_OK) {
        mcpwm_generator_config_t generator_config = {
            .gen_gpio_num = axis->gpio,
        };
        err = mcpwm_new_generator(s_operator, &generator_config, &axis->generator);
    }
    // Periyot başında HIGH, compare değerine gelince LOW: pulse genişliği = compare değeri (us)
    if (err == ESP_OK) {
        err = mcpwm_generator_set_action_on_timer_event(axis->generator,
                MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH));
    }
    if (err == ESP_OK) {
        err = mcpwm_generator_set_action_on_compare_event(axis->generator,
                MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, axis->comparator, MCPWM_GEN_ACTION_LOW));
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s servo (GPIO%d) başlatılamadı: %s", axis->name, axis->gpio, esp_err_to_name(err));
        raise_error(axis->init_error);
        return err;
    }

    axis->angle = home;
    axis->ready = true;
    clear_error(axis->init_error);
    ESP_LOGI(TAG, "%s servo hazır (GPIO%d)", axis->name, axis->gpio);
    return ESP_OK;
}

static void servo_set_angle(servo_axis_t *axis, float angle)
{
    if (!axis->ready) return;

    angle = clamp_angle(axis, angle);
    if (angle == axis->angle) return;   // değişiklik yoksa register'a yazma

    esp_err_t err = mcpwm_comparator_set_compare_value(axis->comparator, angle_to_pulse_us(angle));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s açısı ayarlanamadı: %s", axis->name, esp_err_to_name(err));
        return;
    }
    axis->angle = angle;
}

static float clamp_angle(const servo_axis_t *axis, float angle)
{
    if (angle < axis->min_angle) return axis->min_angle;
    if (angle > axis->max_angle) return axis->max_angle;
    return angle;
}

// 0-180° → SERVO_MIN_PULSE_US - SERVO_MAX_PULSE_US doğrusal dönüşümü
static uint32_t angle_to_pulse_us(float angle)
{
    float pulse = SERVO_MIN_PULSE_US
                + (angle / SERVO_FULL_SCALE_DEG) * (float)(SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US);
    return (uint32_t)lroundf(pulse);
}

#if CONFIG_SERVO_SWEEP_TEST
/**
 * Kalibrasyon testi: servoları sırayla limitlere yavaşça götürür, her hedefte bekler.
 * Uç noktalarda servo vızıldıyorsa pulse aralığı mekanik sınırı aşıyordur.
 */
static void sweep_step(float *pan_target, float *tilt_target)
{
    typedef struct {
        float pan;
        float tilt;
        const char *desc;
    } sweep_waypoint_t;

    static const sweep_waypoint_t waypoints[] = {
        { SERVO_HOME_ANGLE, SERVO_HOME_ANGLE, "başlangıç (düz ileri)" },
        { PAN_MIN_ANGLE,    SERVO_HOME_ANGLE, "pan minimum" },
        { PAN_MAX_ANGLE,    SERVO_HOME_ANGLE, "pan maksimum" },
        { SERVO_HOME_ANGLE, SERVO_HOME_ANGLE, "başlangıç (düz ileri)" },
        { SERVO_HOME_ANGLE, TILT_MIN_ANGLE,   "tilt minimum (en yukarı)" },
        { SERVO_HOME_ANGLE, TILT_MAX_ANGLE,   "tilt maksimum (en aşağı)" },
    };
    const int waypoint_count = sizeof(waypoints) / sizeof(waypoints[0]);
    const float max_step = SWEEP_SPEED_DEG_PER_S * ACTUATOR_PERIOD_MS / 1000.0f;

    static int index = 0;
    static int hold_ticks = -1;     // -1: hedefe gidiliyor, >=0: hedefte bekleniyor

    const sweep_waypoint_t *wp = &waypoints[index];

    if (hold_ticks < 0) {
        // Hedefe sabit hızla yaklaş
        float dp = wp->pan - *pan_target;
        float dt = wp->tilt - *tilt_target;
        *pan_target  += (fabsf(dp) <= max_step) ? dp : copysignf(max_step, dp);
        *tilt_target += (fabsf(dt) <= max_step) ? dt : copysignf(max_step, dt);

        if (*pan_target == wp->pan && *tilt_target == wp->tilt) {
            ESP_LOGI(TAG, "[SWEEP] %d/%d %s: pan %.0f° (%lu us), tilt %.0f° (%lu us)",
                     index + 1, waypoint_count, wp->desc,
                     wp->pan, (unsigned long)angle_to_pulse_us(wp->pan),
                     wp->tilt, (unsigned long)angle_to_pulse_us(wp->tilt));
            hold_ticks = 0;
        }
    } else if (++hold_ticks * ACTUATOR_PERIOD_MS >= SWEEP_HOLD_MS) {
        hold_ticks = -1;
        index = (index + 1) % waypoint_count;
    }
}
#endif
