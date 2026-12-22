#include "communicator.h"
#include "esp_log.h"
#include "topics.h"

#define TAG "nORB"

// topics.h içinde extern olarak bildirilen topic handle'larının tanımları
orb_topic_t *servo_setpoint_topic = NULL;
orb_topic_t *servo_state_topic = NULL;
orb_topic_t *tracking_error_topic = NULL;
orb_topic_t *control_mode_topic = NULL;
orb_topic_t *pid_command_topic = NULL;
orb_topic_t *pid_gains_topic = NULL;

orb_topic_t* orb_advertise(const char *name, size_t size) {
    orb_topic_t *topic = (orb_topic_t *)malloc(sizeof(orb_topic_t));
    if (topic == NULL) {
        ESP_LOGE(TAG, "Topic için hafıza ayrılamadı: %s", name);
        return NULL;
    }

    // strncpy, isim uzunsa sonlandırıcı koymaz; son byte elle sıfırlanır
    strncpy(topic->name, name, ORB_MAX_NAME_LEN - 1);
    topic->name[ORB_MAX_NAME_LEN - 1] = '\0';

    topic->data = calloc(1, size);
    topic->data_size = size;
    topic->updated = false;
    topic->mutex = xSemaphoreCreateMutex();

    if (topic->data == NULL || topic->mutex == NULL) {
        ESP_LOGE(TAG, "Topic veri alanı veya mutex oluşturulamadı: %s", name);
        if (topic->mutex) vSemaphoreDelete(topic->mutex);
        free(topic->data);
        free(topic);
        return NULL;
    }

    ESP_LOGI(TAG, "Topic advertised: %s (%zu bytes)", name, size);
    return topic;
}

bool orb_publish(orb_topic_t *topic, const void *data) {
    if (topic == NULL || data == NULL) return false;

    if (xSemaphoreTake(topic->mutex, portMAX_DELAY) == pdTRUE) {
        memcpy(topic->data, data, topic->data_size);
        topic->updated = true;
        xSemaphoreGive(topic->mutex);
        return true;
    }
    return false;
}

bool orb_copy(orb_topic_t *topic, void *dest) {
    if (topic == NULL || dest == NULL) return false;

    bool has_new_data = false;
    if (xSemaphoreTake(topic->mutex, portMAX_DELAY) == pdTRUE) {
        memcpy(dest, topic->data, topic->data_size);
        has_new_data = topic->updated;
        topic->updated = false; // Okunduktan sonra yeni veri işareti kaldırılır
        xSemaphoreGive(topic->mutex);
    }
    return has_new_data;
}
