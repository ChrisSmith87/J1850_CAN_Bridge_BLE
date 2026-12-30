#include "log_flash.h"
#include "esp_partition.h"

static const esp_partition_t* part;

bool log_flash_open(logs::Flash& f) {
  part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, (esp_partition_subtype_t)0x40, "logs");
  if (!part) return false;
  f.size = part->size;
  f.read = [](uint32_t a, void* d, size_t n) { return esp_partition_read(part, a, d, n) == ESP_OK; };
  f.write = [](uint32_t a, const void* d, size_t n) { return esp_partition_write(part, a, d, n) == ESP_OK; };
  f.erase = [](uint32_t a) { return esp_partition_erase_range(part, a, logs::Store::SECTOR) == ESP_OK; };
  return true;
}
