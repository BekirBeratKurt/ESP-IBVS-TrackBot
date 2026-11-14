#include "device_state_tracker.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_err.h"
#include "sdkconfig.h"

#define TAG "DeviceStateTracker"

#define LED_VIDEO_PIN           CONFIG_LED_VIDEO_PIN
#define LED_COMM_PIN            CONFIG_LED_COMM_PIN
#define LED_ACT_PIN             CONFIG_LED_ACT_PIN
#define LED_STREAM_PIN          CONFIG_LED_STREAM_PIN
#define LED_STREAM_BRIGHTNESS   CONFIG_LED_STREAM_BRIGHTNESS   // yüzde

#define LED_UPDATE_PERIOD_MS    50      // LED desenlerinin güncellenme periyodu
#define LAMP_TEST_MS            300     // Açılış lamba testi süresi

// Desen zamanlamaları
#define FAST_BLINK_PERIOD_MS    400     // 200 ms yanık / 200 ms sönük
#define SLOW_BLINK_PERIOD_MS    2000    // 1 s yanık / 1 s sönük
#define DOUBLE_FLASH_PERIOD_MS  1000    // 100 yanık, 100 sönük, 100 yanık, 700 sönük

// Stream LED'i PWM ayarları. Kamera XCLK, LEDC low-speed timer0 / channel0 kullanır;
// çakışmaması için timer1 / channel1 seçildi.
#define STREAM_LEDC_MODE        LEDC_LOW_SPEED_MODE
#define STREAM_LEDC_TIMER       LEDC_TIMER_1
#define STREAM_LEDC_CHANNEL     LEDC_CHANNEL_1
#define STREAM_LEDC_FREQ_HZ     5000
#define STREAM_LEDC_RESOLUTION  LEDC_TIMER_8_BIT
#define STREAM_LEDC_MAX_DUTY    255

typedef enum {
    LED_PATTERN_OFF = 0,
    LED_PATTERN_SOLID,
    LED_PATTERN_FAST_BLINK,
    LED_PATTERN_SLOW_BLINK,
    LED_PATTERN_DOUBLE_FLASH,
} led_pattern_t;

static device_state_t actual_state = {0};
device_state_t *device_state = &actual_state;

// Hata bitmask'i birden fazla task'tan yazıldığı için critical section ile korunur
static uint8_t s_error_mask = NO_ERROR;
static portMUX_TYPE s_state_mux = portMUX_INITIALIZER_UNLOCKED;

static bool s_stream_led_ready = false;

static void device_state_tracker_init(void);
static void stream_led_init(void);
static void stream_led_set(bool on);
static void lamp_test(void);
static bool pattern_level(led_pattern_t pattern, int64_t now_ms);
static led_pattern_t video_led_pattern(uint8_t mask);
static led_pattern_t comm_led_pattern(uint8_t mask);
static led_pattern_t act_led_pattern(uint8_t mask);
#if CONFIG_LED_DEMO_MODE
static void led_demo_step(int64_t now_ms);
#endif

void device_state_tracker_task(void *pvParameters)
{
    device_state_tracker_init();

    uint8_t prev_mask = get_error_mask();
    bool prev_streaming = false;

    while (1) {
        int64_t now_ms = esp_timer_get_time() / 1000;

#if CONFIG_LED_DEMO_MODE
        led_demo_step(now_ms);
#endif

        uint8_t mask = get_error_mask();
        if (mask != prev_mask) {
            ESP_LOGW(TAG, "Hata bitmask'i değişti: 0x%02X -> 0x%02X", prev_mask, mask);
            prev_mask = mask;
        }

        gpio_set_level(LED_VIDEO_PIN, pattern_level(video_led_pattern(mask), now_ms));
        gpio_set_level(LED_COMM_PIN,  pattern_level(comm_led_pattern(mask),  now_ms));
        gpio_set_level(LED_ACT_PIN,   pattern_level(act_led_pattern(mask),   now_ms));

        bool streaming = device_state->streaming;
        if (streaming != prev_streaming) {
            stream_led_set(streaming);
            prev_streaming = streaming;
        }

        vTaskDelay(pdMS_TO_TICKS(LED_UPDATE_PERIOD_MS));
    }
}

void raise_error(device_error_t error)
{
    taskENTER_CRITICAL(&s_state_mux);
    s_error_mask |= (uint8_t)error;
    taskEXIT_CRITICAL(&s_state_mux);
}

void clear_error(device_error_t error)
{
    taskENTER_CRITICAL(&s_state_mux);
    s_error_mask &= (uint8_t)~error;
    taskEXIT_CRITICAL(&s_state_mux);
}

bool get_error_status(device_error_t error)
{
    return (get_error_mask() & (uint8_t)error) != 0;
}

uint8_t get_error_mask(void)
{
    taskENTER_CRITICAL(&s_state_mux);
    uint8_t mask = s_error_mask;
    taskEXIT_CRITICAL(&s_state_mux);
    return mask;
}

void set_streaming_state(bool streaming)
{
    device_state->streaming = streaming;
}

static void device_state_tracker_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << LED_VIDEO_PIN) | (1ULL << LED_COMM_PIN) | (1ULL << LED_ACT_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&io_conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Hata LED GPIO yapılandırması başarısız: %s", esp_err_to_name(err));
    }

    stream_led_init();
    lamp_test();

    ESP_LOGI(TAG, "Device state tracker başlatıldı (LED_VIDEO=%d, LED_COMM=%d, LED_ACT=%d, LED_STREAM=%d)",
             LED_VIDEO_PIN, LED_COMM_PIN, LED_ACT_PIN, LED_STREAM_PIN);
}

static void stream_led_init(void)
{
    ledc_timer_config_t timer_conf = {
        .speed_mode = STREAM_LEDC_MODE,
        .timer_num = STREAM_LEDC_TIMER,
        .duty_resolution = STREAM_LEDC_RESOLUTION,
        .freq_hz = STREAM_LEDC_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer_conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Stream LED timer yapılandırması başarısız: %s", esp_err_to_name(err));
        return;
    }

    ledc_channel_config_t ch_conf = {
        .gpio_num = LED_STREAM_PIN,
        .speed_mode = STREAM_LEDC_MODE,
        .channel = STREAM_LEDC_CHANNEL,
        .timer_sel = STREAM_LEDC_TIMER,
        .intr_type = LEDC_INTR_DISABLE,
        .duty = 0,
        .hpoint = 0,
    };
    err = ledc_channel_config(&ch_conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Stream LED kanal yapılandırması başarısız: %s", esp_err_to_name(err));
        return;
    }

    s_stream_led_ready = true;
}

static void stream_led_set(bool on)
{
    if (!s_stream_led_ready) return;

    uint32_t duty = on ? (STREAM_LEDC_MAX_DUTY * LED_STREAM_BRIGHTNESS) / 100 : 0;
    ledc_set_duty(STREAM_LEDC_MODE, STREAM_LEDC_CHANNEL, duty);
    ledc_update_duty(STREAM_LEDC_MODE, STREAM_LEDC_CHANNEL);
    ESP_LOGI(TAG, "Stream LED %s", on ? "yandı" : "söndü");
}

static void lamp_test(void)
{
    gpio_set_level(LED_VIDEO_PIN, 1);
    gpio_set_level(LED_COMM_PIN, 1);
    gpio_set_level(LED_ACT_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(LAMP_TEST_MS));
    gpio_set_level(LED_VIDEO_PIN, 0);
    gpio_set_level(LED_COMM_PIN, 0);
    gpio_set_level(LED_ACT_PIN, 0);
}

/**
 * Desenin verilen andaki LED seviyesini hesaplar. Zaman tabanlı olduğu için
 * task periyodundan bağımsızdır ve tüm LED'ler senkron yanıp söner.
 */
static bool pattern_level(led_pattern_t pattern, int64_t now_ms)
{
    switch (pattern) {
        case LED_PATTERN_SOLID:
            return true;
        case LED_PATTERN_FAST_BLINK:
            return (now_ms % FAST_BLINK_PERIOD_MS) < (FAST_BLINK_PERIOD_MS / 2);
        case LED_PATTERN_SLOW_BLINK:
            return (now_ms % SLOW_BLINK_PERIOD_MS) < (SLOW_BLINK_PERIOD_MS / 2);
        case LED_PATTERN_DOUBLE_FLASH: {
            int64_t t = now_ms % DOUBLE_FLASH_PERIOD_MS;
            return (t < 100) || (t >= 200 && t < 300);
        }
        case LED_PATTERN_OFF:
        default:
            return false;
    }
}

// Öncelik: kamera > wifi > ip > server
static led_pattern_t video_led_pattern(uint8_t mask)
{
    if (mask & CAMERA_INIT_ERROR) return LED_PATTERN_SOLID;
    if (mask & WIFI_ERROR)        return LED_PATTERN_FAST_BLINK;
    if (mask & GOT_IP_ERROR)      return LED_PATTERN_DOUBLE_FLASH;
    if (mask & SERVER_ERROR)      return LED_PATTERN_SLOW_BLINK;
    return LED_PATTERN_OFF;
}

static led_pattern_t comm_led_pattern(uint8_t mask)
{
    if (mask & UART_INIT_ERROR) return LED_PATTERN_SOLID;
    return LED_PATTERN_OFF;
}

// İki servo birden hatalıysa sürekli yanık, tek tekse farklı hızda yanıp sönme
static led_pattern_t act_led_pattern(uint8_t mask)
{
    bool pan  = mask & PAN_SERVO_INIT_ERROR;
    bool tilt = mask & TILT_SERVO_INIT_ERROR;
    if (pan && tilt) return LED_PATTERN_SOLID;
    if (pan)         return LED_PATTERN_FAST_BLINK;
    if (tilt)        return LED_PATTERN_SLOW_BLINK;
    return LED_PATTERN_OFF;
}

#if CONFIG_LED_DEMO_MODE
/**
 * Donanım testi: her 4 saniyede bir sıradaki hata kombinasyonunu yapay olarak
 * uygular. Son adımda hata yoktur ve stream LED'i yanar.
 */
static void led_demo_step(int64_t now_ms)
{
    #define DEMO_STEP_MS 4000
    static const uint8_t demo_masks[] = {
        CAMERA_INIT_ERROR,
        WIFI_ERROR,
        GOT_IP_ERROR,
        SERVER_ERROR,
        UART_INIT_ERROR,
        PAN_SERVO_INIT_ERROR,
        TILT_SERVO_INIT_ERROR,
        PAN_SERVO_INIT_ERROR | TILT_SERVO_INIT_ERROR,
        NO_ERROR,   // bu adımda stream LED'i yanar
    };
    static const char *demo_names[] = {
        "CAMERA_INIT_ERROR (LED_VIDEO sürekli)",
        "WIFI_ERROR (LED_VIDEO hızlı)",
        "GOT_IP_ERROR (LED_VIDEO çift flaş)",
        "SERVER_ERROR (LED_VIDEO yavaş)",
        "UART_INIT_ERROR (LED_COMM sürekli)",
        "PAN_SERVO_INIT_ERROR (LED_ACT hızlı)",
        "TILT_SERVO_INIT_ERROR (LED_ACT yavaş)",
        "PAN + TILT (LED_ACT sürekli)",
        "Hata yok, stream LED'i yanık",
    };
    const int step_count = sizeof(demo_masks) / sizeof(demo_masks[0]);
    static int last_step = -1;

    int step = (int)((now_ms / DEMO_STEP_MS) % step_count);
    if (step == last_step) return;
    last_step = step;

    taskENTER_CRITICAL(&s_state_mux);
    s_error_mask = demo_masks[step];
    taskEXIT_CRITICAL(&s_state_mux);
    set_streaming_state(demo_masks[step] == NO_ERROR);

    ESP_LOGI(TAG, "[DEMO] Adım %d/%d: %s", step + 1, step_count, demo_names[step]);
}
#endif
