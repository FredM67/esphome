#include <gtest/gtest.h>

#include <string>

#include "esphome/components/emontx/update/flash_result.h"

namespace esphome::emontx::testing {

struct FlashFailureCase {
  const char *name;
  FlashResult result;
  const char *message;
};

class FlashFailureMessage : public ::testing::TestWithParam<FlashFailureCase> {};

TEST_P(FlashFailureMessage, TellsWhetherTheOldFirmwareIsKept) {
  EXPECT_STREQ(LOG_STR_ARG(flash_failure_message(GetParam().result)), GetParam().message);
}

INSTANTIATE_TEST_SUITE_P(
    EmonTxFlash, FlashFailureMessage,
    ::testing::Values(
        // emonlock, no power, or busy past the bootloader timeout: nothing was erased
        FlashFailureCase{"BootloaderNeverAnswers", FlashResult::FLASH_RESULT_FAILED_UNTOUCHED,
                         "Firmware flash FAILED before erasing; this attempt changed nothing on the emonTx."},
        FlashFailureCase{"FailedAfterErase", FlashResult::FLASH_RESULT_FAILED_ERASED,
                         "Firmware flash FAILED. The emonTx may have no working firmware now: flash it again."}),
    [](const ::testing::TestParamInfo<FlashFailureCase> &info) { return std::string(info.param.name); });

struct FlashCapabilityCase {
  const char *name;
  FlashCapability capability;
  const char *refusal;  // nullptr when a flash is allowed
};

class FlashRefusal : public ::testing::TestWithParam<FlashCapabilityCase> {};

TEST_P(FlashRefusal, AllowsOrSaysWhyNot) {
  const FlashCapability capability = GetParam().capability;
  EXPECT_EQ(flash_allowed(capability), GetParam().refusal == nullptr);
  if (GetParam().refusal == nullptr) {
    EXPECT_EQ(flash_refusal_message(capability), nullptr);
  } else {
    EXPECT_STREQ(LOG_STR_ARG(flash_refusal_message(capability)), GetParam().refusal);
  }
}

INSTANTIATE_TEST_SUITE_P(
    EmonTxFlash, FlashRefusal,
    ::testing::Values(
        FlashCapabilityCase{"Unknown", FlashCapability::FLASH_CAPABILITY_UNKNOWN, nullptr},
        FlashCapabilityCase{"Uart", FlashCapability::FLASH_CAPABILITY_UART, nullptr},
        FlashCapabilityCase{"NoBootloaderLine", FlashCapability::FLASH_CAPABILITY_NO_BOOTLOADER_LINE, nullptr},
        FlashCapabilityCase{"Usb", FlashCapability::FLASH_CAPABILITY_USB,
                            "The emonTx has a USB bootloader: firmware updates over the UART are refused"},
        FlashCapabilityCase{"NotEmon32", FlashCapability::FLASH_CAPABILITY_NOT_EMON32,
                            "No emonTx6 or emonPi3 firmware answers: firmware updates are refused"}),
    [](const ::testing::TestParamInfo<FlashCapabilityCase> &info) { return std::string(info.param.name); });

TEST(EmonTxOfferedLatestVersion, IsTheAvailableOneWhenAllowed) {
  EXPECT_EQ(offered_latest_version(FlashCapability::FLASH_CAPABILITY_UART, "v1.2.1", "v1.2.0"), "v1.2.1");
}

TEST(EmonTxOfferedLatestVersion, IsTheInstalledOneWhenRefused) {
  EXPECT_EQ(offered_latest_version(FlashCapability::FLASH_CAPABILITY_USB, "v1.2.1", "v1.2.0"), "v1.2.0");
}

TEST(EmonTxOfferedLatestVersion, IsEmptyWhenRefusedAndNothingIsInstalled) {
  EXPECT_EQ(offered_latest_version(FlashCapability::FLASH_CAPABILITY_NOT_EMON32, "v1.2.1", ""), "");
}

TEST(EmonTxOfferedLatestVersion, IsEmptyWhenAllowedAndNothingIsAvailable) {
  EXPECT_EQ(offered_latest_version(FlashCapability::FLASH_CAPABILITY_UNKNOWN, "", "v1.2.0"), "");
}

}  // namespace esphome::emontx::testing
