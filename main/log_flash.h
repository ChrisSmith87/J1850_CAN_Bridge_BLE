/* The "logs" flash partition, for LogStore. */
#pragma once
#include "LogStore.h"
bool log_flash_open(logs::Flash& f);     // false = no such partition
