#pragma once

#include "esp_partition.h"

inline constexpr esp_err_t ESP_ERR_IMAGE_INVALID = 0x2002;

struct esp_image_metadata_t {
  uint32_t image_len;
};
struct esp_partition_pos_t {
  uint32_t offset;
  uint32_t size;
};
enum esp_image_load_mode_t { ESP_IMAGE_VERIFY_SILENT };

// There is no app image to keep
inline esp_err_t esp_image_verify(esp_image_load_mode_t /*mode*/, const esp_partition_pos_t * /*pos*/,
                                  esp_image_metadata_t * /*meta*/) {
  return ESP_ERR_IMAGE_INVALID;
}
