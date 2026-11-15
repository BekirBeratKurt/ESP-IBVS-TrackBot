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
    // Topic'ler UART haberleşmesi ve tracker adımlarında eklenecek
}
