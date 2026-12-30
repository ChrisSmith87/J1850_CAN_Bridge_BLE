// What Commands.cpp needs from main.cpp.
#pragma once
#include "ChannelGateway.h"
#include "Channels.h"
#include "LogStore.h"

uint32_t now_ms();
const ch::Gateway& app_gateway();
const logs::Store& app_logs();
const ch::Profile& app_active();
ch::Profile& app_staged();            // edited by "set", takes effect with app_apply()
bool app_apply();                     // save, then restart the requests. false = could not save
void app_status(char* out, size_t n);
void app_scan(uint16_t first, uint16_t last);
bool app_scan_stop();                 // false = no scan was running
uint32_t app_pin();
bool app_set_pin(uint32_t pin);
const char* app_wifi_password();
bool app_set_wifi_password(const char* p);   // used from the next start
void app_time(uint32_t unixNow);             // the phone's clock, to date the logs
bool app_log(bool start);                    // by hand. false = could not
void app_log_auto(bool on);
void app_log_clear();
void app_print(bool on);
void app_print_links();
void app_print_frames();
