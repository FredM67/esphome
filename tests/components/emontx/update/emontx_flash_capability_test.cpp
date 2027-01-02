#include <gtest/gtest.h>

#include <cstdio>
#include <string>
#include <vector>

#include "esphome/components/emontx/emontx.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "../common.h"

namespace esphome::emontx::testing {

namespace {
const char *const UART_REPLY = "  - Bootloader: UART (.bin)\r\n  - Version:    v1.2.1\r\n";
const char *const USB_REPLY = "  - Bootloader: USB (.uf2)\r\n  - Version:    v1.2.1\r\n";
const char *const VERSION_LINE = "  - Version:    v1.2.1\r\n";

class EmonTxFlashCapabilityTest : public ::testing::Test {
 protected:
  void SetUp() override {
    this->sut_.set_uart_parent(&this->uart_);
    this->sut_.add_on_version_callback([this](StringRef) { this->order_.emplace_back("version"); });
    this->sut_.add_on_flash_capability_callback([this](FlashCapability capability) {
      this->order_.emplace_back("capability");
      this->seen_.push_back(capability);
    });
  }

  void TearDown() override { cancel_timers(&this->sut_); }

  void receive_(const char *data) {
    this->uart_.push_rx(data);
    this->sut_.loop();
  }

  void receive_data_line_(int msg) {
    char line[24];
    snprintf(line, sizeof(line), "{\"MSG\":%d}\n", msg);
    this->receive_(line);
  }

  MockUARTComponent uart_;
  EmonTx sut_;
  std::vector<FlashCapability> seen_;
  std::vector<std::string> order_;
};
}  // namespace

TEST_F(EmonTxFlashCapabilityTest, UnknownAtBoot) {
  this->sut_.setup();
  EXPECT_EQ(this->sut_.flash_capability(), FlashCapability::FLASH_CAPABILITY_UNKNOWN);
  EXPECT_TRUE(this->seen_.empty());
}

TEST_F(EmonTxFlashCapabilityTest, UartBootloader) {
  this->receive_(UART_REPLY);
  EXPECT_EQ(this->sut_.flash_capability(), FlashCapability::FLASH_CAPABILITY_UART);
  EXPECT_EQ(this->seen_, std::vector<FlashCapability>{FlashCapability::FLASH_CAPABILITY_UART});
  EXPECT_EQ(this->order_, (std::vector<std::string>{"capability", "version"}));
}

TEST_F(EmonTxFlashCapabilityTest, UsbBootloader) {
  this->receive_(USB_REPLY);
  EXPECT_EQ(this->sut_.flash_capability(), FlashCapability::FLASH_CAPABILITY_USB);
}

TEST_F(EmonTxFlashCapabilityTest, OlderFirmwareHasNoBootloaderLine) {
  this->receive_(VERSION_LINE);
  EXPECT_EQ(this->sut_.flash_capability(), FlashCapability::FLASH_CAPABILITY_NO_BOOTLOADER_LINE);
}

TEST_F(EmonTxFlashCapabilityTest, BootloaderLineOfAnEarlierReplyDoesNotCount) {
  this->receive_(USB_REPLY);
  ASSERT_EQ(this->sut_.flash_capability(), FlashCapability::FLASH_CAPABILITY_USB);
  this->receive_(VERSION_LINE);
  EXPECT_EQ(this->sut_.flash_capability(), FlashCapability::FLASH_CAPABILITY_NO_BOOTLOADER_LINE);
}

TEST_F(EmonTxFlashCapabilityTest, BootloaderLineAfterTheVersionDoesNotCount) {
  this->receive_(VERSION_LINE);
  this->receive_("  - Bootloader: USB (.uf2)\r\n");
  EXPECT_EQ(this->sut_.flash_capability(), FlashCapability::FLASH_CAPABILITY_NO_BOOTLOADER_LINE);
}

TEST_F(EmonTxFlashCapabilityTest, BootloaderLineBeforeAVersionRequestDoesNotCount) {
  this->receive_("  - Bootloader: USB (.uf2)\r\n");
  this->receive_data_line_(10);
  this->receive_data_line_(1);  // restart: the version is asked for again
  this->receive_(VERSION_LINE);
  EXPECT_EQ(this->sut_.flash_capability(), FlashCapability::FLASH_CAPABILITY_NO_BOOTLOADER_LINE);
}

TEST_F(EmonTxFlashCapabilityTest, UnrecognisedBootloaderTextCountsAsNoLine) {
  this->receive_("  - Bootloader: something\r\n");
  this->receive_(VERSION_LINE);
  EXPECT_EQ(this->sut_.flash_capability(), FlashCapability::FLASH_CAPABILITY_NO_BOOTLOADER_LINE);
}

TEST_F(EmonTxFlashCapabilityTest, RetriesRunOutWithDataLines) {
  this->sut_.setup();
  run_timers(300);
  for (int msg = 10; msg < 20; msg++)
    this->receive_data_line_(msg);
  EXPECT_EQ(this->sut_.flash_capability(), FlashCapability::FLASH_CAPABILITY_NOT_EMON32);
  EXPECT_EQ(this->seen_, std::vector<FlashCapability>{FlashCapability::FLASH_CAPABILITY_NOT_EMON32});
}

// A silent emonTx, e.g. after a failed flash, must stay flashable
TEST_F(EmonTxFlashCapabilityTest, SilenceStaysUnknown) {
  this->sut_.setup();
  run_timers(60000);
  EXPECT_EQ(this->sut_.flash_capability(), FlashCapability::FLASH_CAPABILITY_UNKNOWN);
  EXPECT_TRUE(this->seen_.empty());
}

TEST_F(EmonTxFlashCapabilityTest, VersionLineAfterNotEmon32) {
  this->sut_.setup();
  run_timers(300);
  for (int msg = 10; msg < 20; msg++)
    this->receive_data_line_(msg);
  ASSERT_EQ(this->sut_.flash_capability(), FlashCapability::FLASH_CAPABILITY_NOT_EMON32);
  this->receive_(UART_REPLY);
  EXPECT_EQ(this->sut_.flash_capability(), FlashCapability::FLASH_CAPABILITY_UART);
}

TEST_F(EmonTxFlashCapabilityTest, RestartDoesNotResetARefusedState) {
  this->receive_data_line_(10);
  this->receive_(USB_REPLY);
  this->receive_data_line_(1);
  EXPECT_EQ(this->sut_.flash_capability(), FlashCapability::FLASH_CAPABILITY_USB);
}

TEST_F(EmonTxFlashCapabilityTest, SilenceAfterUartKeepsUart) {
  this->receive_data_line_(10);
  this->receive_(UART_REPLY);
  this->receive_data_line_(1);
  run_timers(300);
  EXPECT_EQ(this->sut_.flash_capability(), FlashCapability::FLASH_CAPABILITY_UART);
}

TEST_F(EmonTxFlashCapabilityTest, CallbackOnlyOnChange) {
  this->receive_(UART_REPLY);
  this->receive_(UART_REPLY);
  EXPECT_EQ(this->seen_.size(), 1u);
}

// An automation on the version text sensor may start a flash: it must see the capability of this reply
TEST_F(EmonTxFlashCapabilityTest, VersionTextSensorSeesTheCapabilityOfItsReply) {
  text_sensor::TextSensor version;
  this->sut_.set_version_text_sensor(&version);
  FlashCapability at_publish = FlashCapability::FLASH_CAPABILITY_UNKNOWN;
  version.add_on_state_callback(
      [this, &at_publish](const std::string &) { at_publish = this->sut_.flash_capability(); });
  this->receive_(USB_REPLY);
  EXPECT_EQ(at_publish, FlashCapability::FLASH_CAPABILITY_USB);
}

}  // namespace esphome::emontx::testing
