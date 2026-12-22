#include "uart_comm.h"
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_err.h"
#include "sdkconfig.h"

#include "../device_state_tracker/device_state_tracker.h"
#include "../communicator/communicator.h"
#include "../communicator/topics.h"

#define TAG "UartComm"

// UART0: flash / log / monitor hattıyla aynı (USB-TTL), pinler varsayılan (GPIO1 TX, GPIO3 RX)
#define UART_PORT               UART_NUM_0
#define UART_BAUD_RATE          CONFIG_UART_BAUD_RATE
#define UART_RX_BUF_SIZE        1024
#define UART_TX_BUF_SIZE        1024    // log yazan task'lar UART'ın boşalmasını beklemesin

#define UART_TIMEOUT_MS         CONFIG_UART_TIMEOUT_MS  // 0 = timeout kapalı
#define STATUS_PERIOD_US        (1000 * 1000)           // değişiklik olmasa da $ST gönderim periyodu
#define UART_READ_TIMEOUT_MS    10                      // task döngüsünün en uzun bekleme süresi

#define LINE_MAX_LEN            96      // en uzun geçerli mesajdan epey büyük
#define MAX_FIELDS              6       // komut dahil en fazla alan sayısı

#define ERROR_LIMIT             1.0f    // E komutundaki normalize hata sınırı
#define ANGLE_MIN_DEG           0.0f    // A komutundaki açı sınırları (mekanik limitler actuator'da)
#define ANGLE_MAX_DEG           180.0f

#define PID_REPLY_TIMEOUT_MS    500     // tracker'ın $P komutunu uygulayıp kaydetmesi için en uzun bekleme
#define PID_REPLY_POLL_MS       5

static char s_line[LINE_MAX_LEN];
static size_t s_line_len = 0;
static bool s_line_overflow = false;

static control_mode_e s_mode = CONTROL_MODE_TRACK;
static int64_t s_last_track_msg_us = 0;     // son E / N mesajının alındığı an
static servo_state_t s_servo_state = {0};

static esp_err_t uart_comm_init(void);
static void process_byte(char c);
static void process_line(char *line);
static void handle_command(char **fields, int field_count);
static void set_mode(control_mode_e mode, float manual_pan, float manual_tilt);
static void publish_tracking_error(float ex, float ey, bool target_visible);
static void handle_pid_command(char **fields, int field_count);
static bool send_pid_command(const pid_command_t *cmd);
static void send_line(const char *body);
static void send_status(void);
static void send_ok(const char *cmd);
static void send_error(const char *reason);
static uint8_t calc_checksum(const char *data);
static bool parse_float(const char *str, float *out);

void uart_comm_task(void *pvParameters)
{
    if (uart_comm_init() != ESP_OK) {
        ESP_LOGE(TAG, "UART başlatılamadı, uart_comm_task sonlandırılıyor.");
        vTaskDelete(NULL);
        return;
    }

    uint8_t rx_buf[64];
    uint8_t prev_mask = 0xFF;               // ilk döngüde durum hemen gönderilsin
    control_mode_e prev_mode = s_mode;
    int64_t last_status_us = 0;

    s_last_track_msg_us = esp_timer_get_time();
    set_mode(CONTROL_MODE_TRACK, 0.0f, 0.0f);

    while (1) {
        int len = uart_read_bytes(UART_PORT, rx_buf, sizeof(rx_buf), pdMS_TO_TICKS(UART_READ_TIMEOUT_MS));
        for (int i = 0; i < len; i++) {
            process_byte((char)rx_buf[i]);
        }

        int64_t now = esp_timer_get_time();

        // Takip modunda PC'den mesaj gelmiyorsa servolar son konumda bırakılır
        if (UART_TIMEOUT_MS > 0 && s_mode == CONTROL_MODE_TRACK &&
            (now - s_last_track_msg_us) > (int64_t)UART_TIMEOUT_MS * 1000) {
            ESP_LOGW(TAG, "%d ms boyunca PC'den mesaj gelmedi, mod: TIMEOUT", UART_TIMEOUT_MS);
            set_mode(CONTROL_MODE_TIMEOUT, 0.0f, 0.0f);
        }

        // Son uygulanan servo açıları ($ST için); yeni veri yoksa eski değer kalır
        orb_copy(servo_state_topic, &s_servo_state);

        uint8_t mask = get_error_mask();
        if (mask != prev_mask || s_mode != prev_mode || (now - last_status_us) >= STATUS_PERIOD_US) {
            send_status();
            prev_mask = mask;
            prev_mode = s_mode;
            last_status_us = now;
        }
    }
}

static esp_err_t uart_comm_init(void)
{
    uart_config_t uart_config = {
        .baud_rate = UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_driver_install(UART_PORT, UART_RX_BUF_SIZE, UART_TX_BUF_SIZE, 0, NULL, 0);
    if (err == ESP_OK) {
        err = uart_param_config(UART_PORT, &uart_config);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "UART driver kurulamadı: %s", esp_err_to_name(err));
        raise_error(UART_INIT_ERROR);
        return err;
    }

    // Log'lar (stdout) da artık driver üzerinden yazılır. Böylece log satırları ile
    // protokol mesajları aynı yoldan, satır satır gider ve birbirinin ortasına karışmaz.
    uart_vfs_dev_use_driver(UART_PORT);

    clear_error(UART_INIT_ERROR);
    ESP_LOGI(TAG, "UART hazır (UART%d, %d baud, timeout %d ms)", UART_PORT, UART_BAUD_RATE, UART_TIMEOUT_MS);
    return ESP_OK;
}

/**
 * Gelen byte'ları satır sonuna kadar biriktirir. \r, \n ve \r\n satır sonu kabul edilir.
 */
static void process_byte(char c)
{
    if (c == '\r' || c == '\n') {
        if (s_line_overflow) {
            send_error("FORMAT");
            s_line_overflow = false;
        } else if (s_line_len > 0) {
            s_line[s_line_len] = '\0';
            process_line(s_line);
        }
        s_line_len = 0;
        return;
    }

    if (s_line_len < LINE_MAX_LEN - 1) {
        s_line[s_line_len++] = c;
    } else {
        // Satır çok uzun: satır sonu gelene kadar kalan byte'lar atılır
        s_line_overflow = true;
    }
}

/**
 * Format: $<komut>[,<alan>...][*<checksum>]
 * Checksum opsiyoneldir; varsa $ ile * arasındaki byte'ların XOR'u ile karşılaştırılır.
 */
static void process_line(char *line)
{
    if (line[0] != '$') {
        send_error("FORMAT");
        return;
    }

    char *payload = line + 1;
    char *star = strchr(payload, '*');
    if (star != NULL) {
        *star = '\0';
        const char *cs_str = star + 1;
        if (strlen(cs_str) != 2 || !isxdigit((unsigned char)cs_str[0]) || !isxdigit((unsigned char)cs_str[1])) {
            send_error("FORMAT");
            return;
        }
        uint8_t received = (uint8_t)strtol(cs_str, NULL, 16);
        if (received != calc_checksum(payload)) {
            send_error("CHECKSUM");
            return;
        }
    }

    char *fields[MAX_FIELDS];
    int field_count = 0;
    char *saveptr = NULL;
    for (char *tok = strtok_r(payload, ",", &saveptr);
         tok != NULL;
         tok = strtok_r(NULL, ",", &saveptr)) {
        if (field_count >= MAX_FIELDS) {
            send_error("FORMAT");
            return;
        }
        fields[field_count++] = tok;
    }

    if (field_count == 0 || strlen(fields[0]) != 1) {
        send_error("UNKNOWN");
        return;
    }

    handle_command(fields, field_count);
}

static void handle_command(char **fields, int field_count)
{
    const char cmd = fields[0][0];

    switch (cmd) {
        case 'E': {     // $E,<ex>,<ey> : hedef görüldü
            float ex, ey;
            if (field_count != 3 || !parse_float(fields[1], &ex) || !parse_float(fields[2], &ey)) {
                send_error("FORMAT");
                return;
            }
            if (fabsf(ex) > ERROR_LIMIT || fabsf(ey) > ERROR_LIMIT) {
                send_error("RANGE");
                return;
            }
            publish_tracking_error(ex, ey, true);
            break;
        }

        case 'N': {     // $N : hedef yok
            if (field_count != 1) {
                send_error("FORMAT");
                return;
            }
            publish_tracking_error(0.0f, 0.0f, false);
            break;
        }

        case 'A': {     // $A,<pan>,<tilt> : manuel açı
            float pan, tilt;
            if (field_count != 3 || !parse_float(fields[1], &pan) || !parse_float(fields[2], &tilt)) {
                send_error("FORMAT");
                return;
            }
            if (pan < ANGLE_MIN_DEG || pan > ANGLE_MAX_DEG || tilt < ANGLE_MIN_DEG || tilt > ANGLE_MAX_DEG) {
                send_error("RANGE");
                return;
            }
            set_mode(CONTROL_MODE_MANUAL, pan, tilt);
            send_ok("A");
            break;
        }

        case 'H': {     // $H : başlangıç konumu
            if (field_count != 1) {
                send_error("FORMAT");
                return;
            }
            set_mode(CONTROL_MODE_HOME, 0.0f, 0.0f);
            send_ok("H");
            break;
        }

        case 'T': {     // $T : takip moduna geç
            if (field_count != 1) {
                send_error("FORMAT");
                return;
            }
            // Mesaj henüz gelmemiş olsa da hemen timeout'a düşmesin
            s_last_track_msg_us = esp_timer_get_time();
            set_mode(CONTROL_MODE_TRACK, 0.0f, 0.0f);
            send_ok("T");
            break;
        }

        case 'S': {     // $S : durum iste
            if (field_count != 1) {
                send_error("FORMAT");
                return;
            }
            send_status();
            break;
        }

        case 'P':       // $P,X|Y,<kp>,<ki>,<kd> / $P,X|Y / $P,D : PID kazançları
            handle_pid_command(fields, field_count);
            break;

        default:
            send_error("UNKNOWN");
            break;
    }
}

static void set_mode(control_mode_e mode, float manual_pan, float manual_tilt)
{
    s_mode = mode;
    control_mode_t msg = {
        .mode = mode,
        .manual_pan_deg = manual_pan,
        .manual_tilt_deg = manual_tilt,
    };
    orb_publish(control_mode_topic, &msg);
}

static void publish_tracking_error(float ex, float ey, bool target_visible)
{
    int64_t now = esp_timer_get_time();
    tracking_error_t msg = {
        .ex = ex,
        .ey = ey,
        .target_visible = target_visible,
        .timestamp_us = now,
    };
    orb_publish(tracking_error_topic, &msg);

    s_last_track_msg_us = now;
    // Timeout'tan sonra yeni bir E/N gelirse takip kendiliğinden devam eder
    if (s_mode == CONTROL_MODE_TIMEOUT) {
        ESP_LOGI(TAG, "PC'den mesaj tekrar geliyor, mod: TRACK");
        set_mode(CONTROL_MODE_TRACK, 0.0f, 0.0f);
    }
}

/**
 * $P,X,<kp>,<ki>,<kd> : eksen kazançlarını ayarla ve kaydet  → $OK,P
 * $P,X                : kazançları sor                       → $PV,X,<kp>,<ki>,<kd>
 * $P,D                : kaydı sil, Kconfig varsayılanlarına dön → $OK,P
 * X = pan, Y = tilt. Kazançlar aktif kontrol modunundur (PLAN.md §7).
 */
static void handle_pid_command(char **fields, int field_count)
{
    if (field_count < 2 || strlen(fields[1]) != 1) {
        send_error("FORMAT");
        return;
    }
    const char sel = (char)toupper((unsigned char)fields[1][0]);

    if (sel == 'D') {
        if (field_count != 2) {
            send_error("FORMAT");
            return;
        }
        pid_command_t cmd = { .type = PID_COMMAND_RESET };
        if (send_pid_command(&cmd)) {
            send_ok("P");
        }
        return;
    }

    if (sel != 'X' && sel != 'Y') {
        send_error("FORMAT");
        return;
    }
    const pid_axis_e axis = (sel == 'X') ? PID_AXIS_PAN : PID_AXIS_TILT;

    if (field_count == 2) {
        pid_gains_t gains;
        orb_copy(pid_gains_topic, &gains);
        const pid_gain_set_t *g = (axis == PID_AXIS_PAN) ? &gains.pan : &gains.tilt;
        char body[64];
        snprintf(body, sizeof(body), "PV,%c,%.3f,%.3f,%.3f", sel, g->kp, g->ki, g->kd);
        send_line(body);
        return;
    }

    pid_command_t cmd = { .type = PID_COMMAND_SET, .axis = axis };
    if (field_count != 5 ||
        !parse_float(fields[2], &cmd.gains.kp) ||
        !parse_float(fields[3], &cmd.gains.ki) ||
        !parse_float(fields[4], &cmd.gains.kd)) {
        send_error("FORMAT");
        return;
    }
    const float values[] = { cmd.gains.kp, cmd.gains.ki, cmd.gains.kd };
    for (int i = 0; i < 3; i++) {
        if (values[i] < 0.0f || values[i] > PID_GAIN_MAX) {
            send_error("RANGE");
            return;
        }
    }

    if (send_pid_command(&cmd)) {
        send_ok("P");
    }
}

/**
 * Komutu tracker'a gönderir ve tracker'ın uygulayıp kaydettiğini (pid_gains yayınını)
 * bekler. Böylece $OK,P geldiğinde kazançlar gerçekten geçerlidir ve hemen
 * ardından gelen $P,X sorgusu yeni değerleri döner. Cevap gelmezse $ERR,BUSY.
 */
static bool send_pid_command(const pid_command_t *cmd)
{
    pid_gains_t gains;
    orb_copy(pid_gains_topic, &gains);  // eski "yeni veri" bayrağını temizle (tek okuyucu uart_comm)

    orb_publish(pid_command_topic, cmd);

    for (int waited = 0; waited < PID_REPLY_TIMEOUT_MS; waited += PID_REPLY_POLL_MS) {
        vTaskDelay(pdMS_TO_TICKS(PID_REPLY_POLL_MS));
        if (orb_copy(pid_gains_topic, &gains)) {
            return true;
        }
    }

    ESP_LOGE(TAG, "Tracker $P komutuna %d ms içinde cevap vermedi", PID_REPLY_TIMEOUT_MS);
    send_error("BUSY");
    return false;
}

/**
 * "$<body>*<checksum>\n" yazar. Tek bir fwrite ile gönderildiği için log satırlarının
 * ortasına karışmaz (stdout kilidi satırı bütün halde yazar).
 */
static void send_line(const char *body)
{
    char out[LINE_MAX_LEN + 8];
    int len = snprintf(out, sizeof(out), "$%s*%02X\n", body, calc_checksum(body));
    if (len <= 0 || len >= (int)sizeof(out)) {
        return;
    }
    fwrite(out, 1, len, stdout);
    fflush(stdout);
}

static void send_status(void)
{
    char body[48];
    snprintf(body, sizeof(body), "ST,%02X,%d,%.1f,%.1f",
             get_error_mask(), (int)s_mode, s_servo_state.pan_deg, s_servo_state.tilt_deg);
    send_line(body);
}

static void send_ok(const char *cmd)
{
    char body[16];
    snprintf(body, sizeof(body), "OK,%s", cmd);
    send_line(body);
}

static void send_error(const char *reason)
{
    char body[24];
    snprintf(body, sizeof(body), "ERR,%s", reason);
    send_line(body);
}

static uint8_t calc_checksum(const char *data)
{
    uint8_t cs = 0;
    while (*data) {
        cs ^= (uint8_t)*data++;
    }
    return cs;
}

static bool parse_float(const char *str, float *out)
{
    char *end = NULL;
    float value = strtof(str, &end);
    if (end == str || *end != '\0' || !isfinite(value)) {
        return false;
    }
    *out = value;
    return true;
}
