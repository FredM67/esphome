#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

#include "esphome/components/api/api_pb2.h"
#include "esphome/components/emontx/emontx.h"
#include "esphome/components/emontx/shared_uart.h"
#include "esphome/components/logger/logger.h"
#include "esphome/components/serial_proxy/serial_proxy.h"
#include "common.h"

namespace esphome::emontx::testing {

namespace {

// Only compared, never dereferenced on the paths tested here
api::APIConnection *const CLIENT_A = reinterpret_cast<api::APIConnection *>(0x1);  // NOLINT
api::APIConnection *const CLIENT_B = reinterpret_cast<api::APIConnection *>(0x2);  // NOLINT

class EmonTxSharedTest : public ::testing::Test {
 protected:
  void SetUp() override {
    this->uart_.set_baud_rate(115200);
    this->sut_.set_uart_parent(&this->uart_);
    this->sut_.set_shared_uart(&this->shared_);
    this->sut_.set_serial_proxy(&this->proxy_);
    this->sut_.add_on_data_callback([this](StringRef line) { this->lines_.emplace_back(line.c_str(), line.size()); });
    this->proxy_.set_uart_parent(&this->shared_);
    this->proxy_.call();  // setup()
  }

  void TearDown() override { cancel_timers(&this->sut_); }

  void subscribe_(api::APIConnection *client) {
    ASSERT_EQ(this->proxy_.serial_proxy_request(client, api::enums::SERIAL_PROXY_REQUEST_TYPE_SUBSCRIBE),
              serial_proxy::SerialProxyResult::SERIAL_PROXY_RESULT_OK);
  }
  void unsubscribe_(api::APIConnection *client) {
    ASSERT_EQ(this->proxy_.serial_proxy_request(client, api::enums::SERIAL_PROXY_REQUEST_TYPE_UNSUBSCRIBE),
              serial_proxy::SerialProxyResult::SERIAL_PROXY_RESULT_OK);
  }

  void receive_(const std::string &data) {
    this->uart_.push_rx(data.c_str());
    this->sut_.loop();
  }

  // Reads up to max_len bytes the way the proxy does
  std::string visitor_rx_(size_t max_len = SIZE_MAX) {
    std::string data(std::min(max_len, this->shared_.available()), '\0');
    EXPECT_TRUE(this->shared_.read_array(reinterpret_cast<uint8_t *>(data.data()), data.size()));
    return data;
  }

  MockUARTComponent uart_;
  EmonTx sut_;
  SharedUART shared_{&sut_};
  serial_proxy::SerialProxy proxy_;
  std::vector<std::string> lines_;
};

// 100 characters, so 102 bytes in the shared UART
std::string numbered_line(uint32_t number) {
  char digits[UINT32_MAX_STR_SIZE];
  uint32_to_str(digits, number);
  std::string line = std::string("MSG:") + digits + ",";
  line.resize(100, 'x');
  return line;
}

}  // namespace

TEST_F(EmonTxSharedTest, LineCopiedWithCrLfWhileSubscribed) {
  this->subscribe_(CLIENT_A);
  this->receive_("MSG:1\r\n");
  EXPECT_EQ(this->visitor_rx_(), "MSG:1\r\n");
  this->receive_("MSG:2\n");
  EXPECT_EQ(this->visitor_rx_(), "MSG:2\r\n");
}

TEST_F(EmonTxSharedTest, NothingKeptWithoutAClient) {
  for (size_t i = 0; i < 100; i++)
    this->receive_(numbered_line(i) + "\r\n");
  EXPECT_EQ(this->lines_.size(), 100u);
  EXPECT_EQ(this->shared_.available(), 0u);

  // Nor for a client that comes later
  this->subscribe_(CLIENT_A);
  EXPECT_EQ(this->shared_.available(), 0u);
}

TEST_F(EmonTxSharedTest, EmptyAndOverlongLinesNotCopied) {
  this->subscribe_(CLIENT_A);
  this->receive_("\r\n");
  this->receive_(std::string(MAX_LINE_LENGTH + 1, 'a') + "\n");
  EXPECT_EQ(this->shared_.available(), 0u);
}

TEST_F(EmonTxSharedTest, FullLengthLineIsCopied) {
  this->subscribe_(CLIENT_A);
  const std::string line = std::string(MAX_LINE_LENGTH, 'a') + "\r\n";
  this->receive_(line);
  EXPECT_EQ(this->shared_.available(), 1026u);
  EXPECT_EQ(this->visitor_rx_(), line);
}

TEST_F(EmonTxSharedTest, LineThatDoesNotFitIsDroppedWhole) {
  this->subscribe_(CLIENT_A);
  constexpr size_t fitting = SHARED_UART_RX_BUFFER_SIZE / 102;
  constexpr size_t sent = fitting + 10;
  std::string expected;
  for (size_t i = 0; i < sent; i++) {
    this->receive_(numbered_line(i) + "\r\n");
    if (i < fitting)
      expected += numbered_line(i) + "\r\n";
  }
  EXPECT_EQ(this->lines_.size(), sent);  // the hub itself saw every line
  EXPECT_EQ(this->visitor_rx_(), expected);

  this->receive_("MSG:99\r\n");
  EXPECT_EQ(this->visitor_rx_(), "MSG:99\r\n");
}

// The last two free bytes take the CR LF: a line without room for both is dropped, never cut
TEST_F(EmonTxSharedTest, LineEndCountsTowardsTheRoom) {
  const std::string filler(SHARED_UART_RX_BUFFER_SIZE - 2 - 7, 'a');
  ASSERT_TRUE(this->shared_.inject_line(filler.data(), filler.size()));  // 7 bytes left
  EXPECT_FALSE(this->shared_.inject_line("123456", 6));
  EXPECT_EQ(this->shared_.available(), SHARED_UART_RX_BUFFER_SIZE - 7);
  EXPECT_TRUE(this->shared_.inject_line("12345", 5));
  EXPECT_EQ(this->visitor_rx_(), filler + "\r\n12345\r\n");
}

TEST_F(EmonTxSharedTest, FullBufferWarnsOnceUntilALineFits) {
  this->subscribe_(CLIENT_A);
  logger::Logger *previous = logger::global_logger;
  logger::Logger logger{0};
  logger.pre_setup();
  logger.set_log_level(ESPHOME_LOG_LEVEL_WARN);
  size_t warnings = 0;
  logger.add_log_callback([&warnings](uint8_t, const char *, const char *message, size_t len) {
    if (std::string(message, len).find("Shared UART full, dropping lines") != std::string::npos)
      warnings++;
  });
  const auto overfill = [this]() {
    for (size_t i = 0; i < 50; i++)
      this->receive_(numbered_line(i) + "\r\n");
  };
  overfill();
  EXPECT_EQ(warnings, 1u);
  this->visitor_rx_();
  overfill();
  EXPECT_EQ(warnings, 2u);
  logger::global_logger = previous;
}

TEST_F(EmonTxSharedTest, NewClientGetsNoOldLines) {
  this->subscribe_(CLIENT_A);
  this->receive_("MSG:1\r\nMSG:2\r\n");
  ASSERT_GT(this->shared_.available(), 0u);
  this->unsubscribe_(CLIENT_A);
  this->subscribe_(CLIENT_B);
  // No hub loop() in between: the proxy's own available() must notice
  EXPECT_EQ(this->shared_.available(), 0u);
  this->receive_("MSG:3\r\n");
  EXPECT_EQ(this->visitor_rx_(), "MSG:3\r\n");
}

// One API connection that reopens the port between two checks counts as the same session
TEST_F(EmonTxSharedTest, SameClientKeepsItsLines) {
  this->subscribe_(CLIENT_A);
  this->receive_("MSG:1\r\n");
  ASSERT_EQ(this->shared_.available(), 7u);
  this->unsubscribe_(CLIENT_A);
  this->subscribe_(CLIENT_A);
  EXPECT_EQ(this->visitor_rx_(), "MSG:1\r\n");
}

TEST_F(EmonTxSharedTest, BufferKeptAcrossAPause) {
  this->subscribe_(CLIENT_A);
  const std::string line = std::string(398, 'a') + "\r\n";
  this->receive_(line);
  std::string received = this->visitor_rx_(256);
  this->sut_.set_paused(true);
  this->receive_("LOST\r\n");
  this->sut_.set_paused(false);
  this->sut_.loop();
  this->receive_("MSG:2\r\n");
  received += this->visitor_rx_();
  EXPECT_EQ(received, line + "MSG:2\r\n");
}

TEST_F(EmonTxSharedTest, NoNewLinesWhilePaused) {
  this->subscribe_(CLIENT_A);
  this->sut_.set_paused(true);
  this->receive_("MSG:1\r\n");
  EXPECT_EQ(this->shared_.available(), 0u);
}

// The hub notices the client while paused too, not only when the proxy reads
TEST_F(EmonTxSharedTest, ClientChangeNoticedWhilePaused) {
  this->subscribe_(CLIENT_A);
  this->receive_("MSG:1\r\n");
  this->sut_.set_paused(true);
  this->unsubscribe_(CLIENT_A);
  this->sut_.loop();
  this->subscribe_(CLIENT_A);
  EXPECT_EQ(this->shared_.available(), 0u);
}

TEST_F(EmonTxSharedTest, BaudRateChangeLeavesTheRealUartAlone) {
  this->shared_.set_baud_rate(9600);
#ifdef USE_UART_LOAD_SETTINGS
  this->shared_.load_settings(true);
#endif
  EXPECT_EQ(this->shared_.get_baud_rate(), 9600u);
  EXPECT_EQ(this->uart_.get_baud_rate(), 115200u);
  EXPECT_TRUE(this->uart_.tx.empty());
}

}  // namespace esphome::emontx::testing
