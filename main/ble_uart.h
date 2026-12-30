/* Bluetooth LE serial link (Nordic UART Service), one phone at a time, PIN required.
 * All functions are called from the main loop. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
void ble_uart_init(const char *name, uint32_t pin);
void ble_uart_set_pin(uint32_t pin);     /* also forgets every paired phone */
void ble_uart_service(void);             /* call every loop pass */
bool ble_uart_ready(void);               /* a phone is connected and gave the PIN */
size_t ble_uart_read(char *out, size_t n);
bool ble_uart_write(const char *s, size_t n);   /* false = no room: nothing queued */
#ifdef __cplusplus
}
#endif
