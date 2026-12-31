#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

// One partition in RAM, without the rules of real flash
using esp_err_t = int;
inline constexpr esp_err_t ESP_OK = 0;

struct esp_partition_t {
  uint32_t address;
  uint32_t size;
  uint32_t erase_size;
  const char *label;
  uint8_t *data;
};

inline const char *esp_err_to_name(esp_err_t /*err*/) { return "error"; }

inline esp_err_t esp_partition_erase_range(const esp_partition_t *partition, size_t offset, size_t size) {
  std::memset(partition->data + offset, 0xFF, size);
  return ESP_OK;
}
inline esp_err_t esp_partition_write(const esp_partition_t *partition, size_t offset, const void *src, size_t size) {
  std::memcpy(partition->data + offset, src, size);
  return ESP_OK;
}
inline esp_err_t esp_partition_read(const esp_partition_t *partition, size_t offset, void *dst, size_t size) {
  std::memcpy(dst, partition->data + offset, size);
  return ESP_OK;
}
