#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "sdkconfig.h"

#include "../libs/communicator/communicator.h"
#include "../libs/communicator/topics.h"
#include "../libs/device_state_tracker/device_state_tracker.h"
#include "../libs/custom_wifi/custom_wifi.h"
#include "../libs/camera_driver/camera_driver.h"
#include "../libs/http_web_server/http_web_server.h"
#include "../libs/actuator_control/actuator_control.h"
#include "../libs/uart_comm/uart_comm.h"
#include "../libs/tracker/tracker.h"

#define TAG "MAIN"

static void nvs_init(void);
static void advertise_all_topics(void);

void app_main(void)
{
    ESP_LOGI(TAG, "App started");

    // Wi-Fi sürücüsü kalibrasyon verilerini NVS'de tuttuğu için en başta başlatılır
    nvs_init();

    advertise_all_topics();

    // İlk task: sonraki init hatalarını LED'lerde gösterebilmek için
    xTaskCreate(device_state_tracker_task, "device_state_tracker_task", 4096, NULL, 5, NULL);

    // Servolar mümkün olan en erken anda başlangıç açısına alınır.
    // Kontrol tarafı core 1'de; Wi-Fi ve kamera ağırlıklı olarak core 0'da çalışır.
    xTaskCreatePinnedToCore(actuator_task, "actuator_task", 4096, NULL, 4, NULL, 1);

    // PID / takip mantığı: servo_setpoint'e yazan tek task. Kazançları NVS'den okur.
    xTaskCreatePinnedToCore(tracker_task, "tracker_task", 4096, NULL, 4, NULL, 1);

    // PC ile UART haberleşmesi (komutlar, $ST durum mesajları); kontrol tarafıyla aynı çekirdekte
    xTaskCreatePinnedToCore(uart_comm_task, "uart_comm_task", 4096, NULL, 4, NULL, 1);

    // Bloklamaz; bağlantı arka planda kurulur
    wifi_start();

    // Hata durumunda CAMERA_INIT_ERROR kaldırılır, stream/capture istekleri 500 döner
    camera_init();

    // Wi-Fi + IP hazır olduğunda sunucuları başlatır
    xTaskCreate(web_server_handler_task, "web_server_handler_task", 4096, NULL, 4, NULL);
}

static void nvs_init(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
        ESP_LOGI(TAG, "NVS silindi ve yeniden başlatıldı");
    }
    ESP_ERROR_CHECK(ret);
}

static void advertise_all_topics(void)
{
    servo_setpoint_topic = orb_advertise(SERVO_SETPOINT_TOPIC, sizeof(servo_setpoint_t));
    servo_state_topic    = orb_advertise(SERVO_STATE_TOPIC,    sizeof(servo_state_t));
    tracking_error_topic = orb_advertise(TRACKING_ERROR_TOPIC, sizeof(tracking_error_t));
    control_mode_topic   = orb_advertise(CONTROL_MODE_TOPIC,   sizeof(control_mode_t));
    pid_command_topic    = orb_advertise(PID_COMMAND_TOPIC,    sizeof(pid_command_t));
    pid_gains_topic      = orb_advertise(PID_GAINS_TOPIC,      sizeof(pid_gains_t));
}
