#pragma once

#include <cstdint>

#include "esphome/core/log.h"
#include "../emontx.h"

namespace esphome::emontx {

/// How a flash ended. FAILED_UNTOUCHED: before the first erase, so this attempt left the flash as it was.
enum class FlashResult : uint8_t {
  FLASH_RESULT_SUCCEEDED,
  FLASH_RESULT_FAILED_UNTOUCHED,
  FLASH_RESULT_FAILED_ERASED,
};

/// What a failed flash logs.
inline const LogString *flash_failure_message(FlashResult result) {
  if (result == FlashResult::FLASH_RESULT_FAILED_UNTOUCHED)
    return LOG_STR("Firmware flash FAILED before erasing; this attempt changed nothing on the emonTx.");
  return LOG_STR("Firmware flash FAILED. The emonTx may have no working firmware now: flash it again.");
}

inline bool flash_allowed(FlashCapability capability) {
  return capability != FlashCapability::FLASH_CAPABILITY_USB &&
         capability != FlashCapability::FLASH_CAPABILITY_NOT_EMON32;
}

/// Why a flash is refused, for the log; nullptr when allowed.
inline const LogString *flash_refusal_message(FlashCapability capability) {
  if (flash_allowed(capability))
    return nullptr;
  if (capability == FlashCapability::FLASH_CAPABILITY_USB)
    return LOG_STR("The emonTx has a USB bootloader: firmware updates over the UART are refused");
  return LOG_STR("No emonTx6 or emonPi3 firmware answers: firmware updates are refused");
}

}  // namespace esphome::emontx
