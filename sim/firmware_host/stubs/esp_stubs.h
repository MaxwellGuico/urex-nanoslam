/* Just enough of ESP-IDF and FreeRTOS to run main/team_task.c on a laptop. */
#pragma once
#include <assert.h>
#include <pthread.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
static inline const char *esp_err_to_name(esp_err_t e) { return e ? "error" : "ok"; }
#define ESP_LOGI(t, f, ...) printf("I %s: " f "\n", t, ##__VA_ARGS__)
#define ESP_LOGW(t, f, ...) printf("W %s: " f "\n", t, ##__VA_ARGS__)
#define ESP_LOGE(t, f, ...) printf("E %s: " f "\n", t, ##__VA_ARGS__)
#define MALLOC_CAP_SPIRAM 1
#define MALLOC_CAP_8BIT 2
#define MALLOC_CAP_INTERNAL 4
#define heap_caps_calloc(n, s, c) calloc(n, s)
#define heap_caps_malloc(s, c) malloc(s)
#define heap_caps_get_free_size(c) 30000u
#define heap_caps_get_minimum_free_size(c) 20000u
int64_t esp_timer_get_time(void);
uint32_t esp_random(void);

typedef int BaseType_t;
typedef uint32_t TickType_t;
typedef void *TaskHandle_t;
typedef struct queue *QueueHandle_t;
typedef int StaticQueue_t;
#define pdTRUE 1
#define pdPASS 1
#define pdMS_TO_TICKS(ms) (ms)
QueueHandle_t xQueueCreateStatic(int len, size_t size, uint8_t *storage, StaticQueue_t *ctrl);
BaseType_t xQueueSend(QueueHandle_t q, const void *item, TickType_t wait);
BaseType_t xQueueReceive(QueueHandle_t q, void *item, TickType_t wait);
void vTaskDelay(TickType_t t);
BaseType_t xTaskCreatePinnedToCoreWithCaps(void (*fn)(void *), const char *name, uint32_t stack, void *arg,
                                           int prio, TaskHandle_t *h, int core, int caps);
#define uxTaskGetStackHighWaterMark(h) 5000u

#define ESP_NOW_ETH_ALEN 6
#define WIFI_IF_STA 0
#define WIFI_PS_NONE 0
typedef int wifi_second_chan_t;
typedef struct { int unused; } esp_now_recv_info_t;
typedef struct { uint8_t peer_addr[6]; uint8_t channel; int ifidx; bool encrypt; } esp_now_peer_info_t;
typedef void (*esp_now_recv_cb_t)(const esp_now_recv_info_t *, const uint8_t *, int);
esp_err_t esp_now_init(void);
esp_err_t esp_now_register_recv_cb(esp_now_recv_cb_t cb);
#define esp_now_add_peer(p) ((void)(p), ESP_OK)
esp_err_t esp_now_get_version(uint32_t *v);
esp_err_t esp_now_send(const uint8_t *to, const void *data, size_t len);
#define esp_wifi_set_ps(x) ((void)(x))
esp_err_t esp_wifi_get_channel(uint8_t *ch, wifi_second_chan_t *second);
