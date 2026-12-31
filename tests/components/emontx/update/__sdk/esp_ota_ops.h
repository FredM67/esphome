#pragma once

#include "esp_partition.h"

inline const esp_partition_t *esp_ota_get_next_update_partition(const esp_partition_t * /*start_from*/) {
  static uint8_t data[4096];
  static const esp_partition_t PARTITION{0x10000, sizeof(data), sizeof(data), "app1", data};
  return &PARTITION;
}
