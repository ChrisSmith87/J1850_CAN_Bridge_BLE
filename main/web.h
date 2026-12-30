/* The bridge's own Wi-Fi network with the setup page, a WebSocket carrying the same text
 * commands as Bluetooth, and log downloads. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include "LogStore.h"

void web_init(const char* ssid, const char* password, const logs::Store* store);
bool web_ready();                              // a page is connected
size_t web_read(char* out, size_t n);
bool web_write(const char* s, size_t n);       // false = no room: nothing queued
