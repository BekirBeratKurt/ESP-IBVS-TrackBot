#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "sdkconfig.h"

// Maksimum topic ismi uzunluğu
#define ORB_MAX_NAME_LEN CONFIG_ORB_MAX_NAME_LEN

typedef struct {
    char name[ORB_MAX_NAME_LEN];
    void *data;
    size_t data_size;
    SemaphoreHandle_t mutex;
    bool updated;
} orb_topic_t;

/**
 * @brief Yeni bir topic tanımlar ve hafıza ayırır. Task'lar başlamadan (main içinde) çağrılmalıdır.
 * @param name Topic ismi (topics.h içindeki makrolardan biri)
 * @param size Topic'in taşıdığı veri tipinin boyutu
 * @return Topic handle'ı, hafıza ayrılamazsa NULL
 */
orb_topic_t* orb_advertise(const char *name, size_t size);

/**
 * @brief Veriyi ilgili topic'e yazar (Publish).
 * @return Yazma başarılıysa true
 */
bool orb_publish(orb_topic_t *topic, const void *data);

/**
 * @brief Topic'teki son veriyi okur (Subscribe/Copy).
 * @return Son okumadan beri yeni veri geldiyse true
 */
bool orb_copy(orb_topic_t *topic, void *dest);
