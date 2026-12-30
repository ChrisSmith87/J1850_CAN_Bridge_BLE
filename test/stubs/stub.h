// Just enough of ESP-IDF to compile the firmware on a PC (see bridge_test.cpp).
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_ERROR_CHECK(x) ((void)(x))
#define RTC_NOINIT_ATTR
#define ESP_RST_POWERON 1
#ifdef __cplusplus
extern "C" {
#endif
int esp_reset_reason(void);
int64_t esp_timer_get_time(void);
uint32_t esp_random(void);
void bootloader_random_enable(void);
void bootloader_random_disable(void);
typedef enum { GPIO_NUM_4 = 4, GPIO_NUM_16 = 16, GPIO_NUM_17, GPIO_NUM_21 = 21, GPIO_NUM_22, GPIO_NUM_23, GPIO_NUM_32 = 32, GPIO_NUM_33, GPIO_NUM_39 = 39 } gpio_num_t;
enum { GPIO_MODE_INPUT, GPIO_MODE_OUTPUT };
typedef struct { uint64_t pin_bit_mask; int mode; } gpio_config_t;
int gpio_config(const gpio_config_t*);
int gpio_set_level(int, int);
enum { UART_NUM_0, UART_NUM_1, UART_NUM_2 };
int uart_driver_install(int, int, int, int, void*, int);
int uart_read_bytes(int, void*, uint32_t, int);
void uart_vfs_dev_use_driver(int);
#ifdef __cplusplus
}
#endif
