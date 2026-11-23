#include "custom_wifi.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_err.h"
#include "mdns.h"
#include "sdkconfig.h"

#include "../device_state_tracker/device_state_tracker.h"

#define TAG "CustomWifi"

#define WIFI_SSID           CONFIG_WIFI_SSID
#define WIFI_PASS           CONFIG_WIFI_PASSWORD
#define WIFI_MAXIMUM_RETRY  CONFIG_WIFI_RETRY_COUNT
#define WIFI_HOSTNAME       CONFIG_WIFI_HOSTNAME

#define MDNS_INSTANCE_NAME  "ESP-IBVS-TrackBot"

static int s_retry_num = 0;
static char s_ip_str[16] = "";

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data);
static void ip_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data);
static void mdns_start(void);

void wifi_start(void)
{
    // Bağlantı kurulana kadar iki hata da aktif
    raise_error((device_error_t)(WIFI_ERROR | GOT_IP_ERROR));

    esp_err_t err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(err);

    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(err);

    esp_netif_t *sta_netif = esp_netif_create_default_wifi_sta();

    // DHCP hostname: router'ın bağlı cihazlar listesinde bu isimle görünür.
    // Bağlantı kurulmadan önce ayarlanmalıdır.
    esp_err_t hn_err = esp_netif_set_hostname(sta_netif, WIFI_HOSTNAME);
    if (hn_err != ESP_OK) {
        ESP_LOGW(TAG, "DHCP hostname ayarlanamadı: %s", esp_err_to_name(hn_err));
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &ip_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_LOST_IP, &ip_event_handler, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
            // Şifre boşsa açık ağa da bağlanabilsin
            .threshold.authmode = (strlen(WIFI_PASS) == 0) ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    // Güç tasarrufu modu her beacon aralığında radyoyu uyutur ve stream'e
    // onlarca ms gecikme ekler; görüntü akışı için kapatılır.
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    // mDNS, Wi-Fi olaylarını kendisi takip eder; IP alındığında ismi otomatik duyurur
    mdns_start();

    ESP_LOGI(TAG, "Wi-Fi başlatıldı, '%s' ağına bağlanılıyor...", WIFI_SSID);
}

/**
 * IP yerine <hostname>.local ile erişim için mDNS'i başlatır ve HTTP servislerini duyurur.
 * mDNS kritik değildir: başarısız olursa sadece uyarı verilir, cihaz IP ile çalışmaya devam eder.
 */
static void mdns_start(void)
{
    esp_err_t err = mdns_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "mDNS başlatılamadı: %s (cihaza sadece IP ile erişilebilir)", esp_err_to_name(err));
        return;
    }

    mdns_hostname_set(WIFI_HOSTNAME);
    mdns_instance_name_set(MDNS_INSTANCE_NAME);

    // Ağdaki cihazları listeleyen uygulamalar için servis duyuruları
    mdns_service_add("TrackBot Control", "_http", "_tcp", CONFIG_WEB_CONTROL_PORT, NULL, 0);
    mdns_service_add("TrackBot Stream", "_http", "_tcp", CONFIG_WEB_STREAM_PORT, NULL, 0);

    ESP_LOGI(TAG, "mDNS başlatıldı: %s.local", WIFI_HOSTNAME);
}

const char *wifi_get_ip(void)
{
    return s_ip_str;
}

int8_t wifi_get_rssi(void)
{
    wifi_ap_record_t ap_info;
    if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK) {
        return ap_info.rssi;
    }
    return 0;
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    switch (event_id) {
        case WIFI_EVENT_STA_START:
            esp_wifi_connect();
            break;

        case WIFI_EVENT_STA_CONNECTED:
            ESP_LOGI(TAG, "Wi-Fi bağlantısı kuruldu, IP bekleniyor");
            clear_error(WIFI_ERROR);
            s_retry_num = 0;
            break;

        case WIFI_EVENT_STA_DISCONNECTED: {
            wifi_event_sta_disconnected_t *event = (wifi_event_sta_disconnected_t *)event_data;
            raise_error((device_error_t)(WIFI_ERROR | GOT_IP_ERROR));
            s_ip_str[0] = '\0';

            if (s_retry_num < WIFI_MAXIMUM_RETRY) {
                ++s_retry_num;
                ESP_LOGW(TAG, "Wi-Fi bağlantısı yok (sebep: %d), yeniden deneniyor // Deneme : %d/%d",
                         event->reason, s_retry_num, WIFI_MAXIMUM_RETRY);
                esp_wifi_connect();
            } else {
                ESP_LOGE(TAG, "Tüm Wi-Fi bağlantı denemeleri başarısız oldu. Cihaz yeniden başlatılıyor.");
                esp_restart();
            }
            break;
        }

        default:
            break;
    }
}

static void ip_event_handler(void *arg, esp_event_base_t event_base,
                             int32_t event_id, void *event_data)
{
    if (event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        snprintf(s_ip_str, sizeof(s_ip_str), IPSTR, IP2STR(&event->ip_info.ip));
        clear_error(GOT_IP_ERROR);

        ESP_LOGI(TAG, "~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~");
        ESP_LOGI(TAG, "IP adresi alındı: %s", s_ip_str);
        ESP_LOGI(TAG, "Kontrol sayfası : http://%s.local:%d/  (yedek: http://%s:%d/)",
                 WIFI_HOSTNAME, CONFIG_WEB_CONTROL_PORT, s_ip_str, CONFIG_WEB_CONTROL_PORT);
        ESP_LOGI(TAG, "Stream adresi   : http://%s.local:%d/stream  (yedek: http://%s:%d/stream)",
                 WIFI_HOSTNAME, CONFIG_WEB_STREAM_PORT, s_ip_str, CONFIG_WEB_STREAM_PORT);
        ESP_LOGI(TAG, "~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~");
    } else if (event_id == IP_EVENT_STA_LOST_IP) {
        ESP_LOGW(TAG, "IP adresi kaybedildi");
        s_ip_str[0] = '\0';
        raise_error(GOT_IP_ERROR);
    }
}
