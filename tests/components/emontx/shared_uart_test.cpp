#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "esphome/components/api/api_pb2.h"
#include "esphome/components/emontx/emontx.h"
#include "esphome/components/emontx/shared_uart.h"
#include "esphome/components/logger/logger.h"
#include "esphome/components/serial_proxy/serial_proxy.h"
#include "common.h"

#ifdef USE_EMONTX_SHARED_UART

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

  void visitor_write_(const std::string &data) {
    this->shared_.write_array(reinterpret_cast<const uint8_t *>(data.data()), data.size());
  }

  std::string tx_() const { return std::string(this->uart_.tx.begin(), this->uart_.tx.end()); }

  // Lets passes loop() passes go by, each more than a gap after the one before
  void gaps_(size_t passes) {
    for (size_t i = 0; i < passes; i++) {
      run_timers(SENDER_GAP_MS + 10);
      this->sut_.loop();
    }
  }

  void pause_() {
    this->sut_.set_paused(true);
    this->sut_.loop();
  }
  void resume_() {
    this->sut_.set_paused(false);
    this->sut_.loop();
  }

  // Reads up to max_len bytes the way the proxy does
  std::string visitor_rx_(size_t max_len = SIZE_MAX) {
    std::string data(std::min(max_len, this->shared_.available()), '\0');
    EXPECT_TRUE(this->shared_.read_array(reinterpret_cast<uint8_t *>(data.data()), data.size()));
    return data;
  }

  // How long on_shutdown() took
  uint32_t shutdown_() {
    const uint32_t start = millis();
    this->sut_.on_shutdown();
    return millis() - start;
  }

  MockUARTComponent uart_;
  EmonTx sut_;
  SharedUART shared_{&sut_};
  serial_proxy::SerialProxy proxy_;
  std::vector<std::string> lines_;
};

class EmonTxSharedAutoTest : public EmonTxSharedTest {
 protected:
  void SetUp() override {
    EmonTxSharedTest::SetUp();
    this->sut_.set_lock_on_reboot(LockOnReboot::LOCK_ON_REBOOT_AUTO);
  }

  void report_version_(const char *version) { this->receive_(std::string("  - Version:    ") + version + "\r\n"); }

  // The first line after a resume is skipped, unless the pause ended between two lines
  void report_version_after_resume_(const char *version) {
    this->receive_("> Firmware:\r\n");
    this->report_version_(version);
  }
};

// Collects the hub's warnings, or all messages up to `level`, while it lives
class WarningLog {
 public:
  explicit WarningLog(uint8_t level = ESPHOME_LOG_LEVEL_WARN) : previous_(logger::global_logger) {
    this->logger_.pre_setup();
    this->logger_.set_log_level(level);
    this->logger_.add_log_callback([this](uint8_t, const char *, const char *message, size_t len) {
      this->messages_.emplace_back(message, len);
      if (this->on_message)
        this->on_message(std::string(message, len));
    });
  }
  ~WarningLog() { logger::global_logger = this->previous_; }

  // Runs within the log call, as a logger.on_message automation does
  std::function<void(const std::string &)> on_message;

  size_t count(const std::string &text) const {
    return std::count_if(this->messages_.begin(), this->messages_.end(),
                         [&text](const std::string &message) { return message.find(text) != std::string::npos; });
  }

 protected:
  logger::Logger *previous_;
  logger::Logger logger_{0};
  std::vector<std::string> messages_;
};

size_t count_of(const std::string &text, const std::string &part) {
  size_t count = 0;
  for (size_t pos = text.find(part); pos != std::string::npos; pos = text.find(part, pos + part.size()))
    count++;
  return count;
}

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

// Whatever the proxy calls first
TEST_F(EmonTxSharedTest, NewClientReadsNoOldLineWithoutAvailable) {
  uint8_t data[7];
  this->subscribe_(CLIENT_A);
  this->receive_("MSG:1\r\n");
  this->unsubscribe_(CLIENT_A);
  this->subscribe_(CLIENT_B);
  EXPECT_FALSE(this->shared_.read_array(data, sizeof(data)));

  this->receive_("MSG:2\r\n");
  this->unsubscribe_(CLIENT_B);
  this->subscribe_(CLIENT_A);
  EXPECT_FALSE(this->shared_.peek_byte(data));

  this->receive_("MSG:3\r\n");
  ASSERT_TRUE(this->shared_.peek_byte(data));
  EXPECT_EQ(data[0], 'M');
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

TEST_F(EmonTxSharedTest, DumpConfigNamesTheSharedUart) {
  const WarningLog log(ESPHOME_LOG_LEVEL_CONFIG);
  this->sut_.dump_config();
  EXPECT_EQ(log.count("Shared UART: yes"), 1u);
  EmonTx other;
  other.dump_config();
  EXPECT_EQ(log.count("Shared UART: yes"), 1u);
}

#ifdef USE_UART_DEBUGGER
TEST_F(EmonTxSharedTest, UartDebuggerSeesWhatTheVisitorWrites) {
  std::string written;
  this->shared_.add_debug_callback([&written](uart::UARTDirection direction, uint8_t byte) {
    if (direction == uart::UART_DIRECTION_TX)
      written += static_cast<char>(byte);
  });
  this->visitor_write_("e\b\r\nv\n");
  EXPECT_EQ(written, "e\b\r\nv\n");
}
#endif

TEST_F(EmonTxSharedTest, VisitorCommandReachesTheEmonTxOnce) {
  this->subscribe_(CLIENT_A);
  this->visitor_write_("v\r\n");
  this->sut_.loop();
  EXPECT_EQ(this->tx_(), "v\n");
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "v\n");
}

TEST_F(EmonTxSharedTest, VisitorCommandInTwoWrites) {
  this->subscribe_(CLIENT_A);
  this->visitor_write_("e");
  this->sut_.loop();
  EXPECT_EQ(this->tx_(), "");
  this->visitor_write_("1\n");
  this->sut_.loop();
  EXPECT_EQ(this->tx_(), "e1\n");
}

TEST_F(EmonTxSharedTest, CommandsFromAllSendersAGapApart) {
  this->sut_.set_lock_on_reboot(LockOnReboot::LOCK_ON_REBOOT_ALWAYS);
  this->subscribe_(CLIENT_A);
  this->visitor_write_("a230\n");
  this->sut_.send_command("t");
  this->sut_.setup();

  std::vector<std::string> sent;
  std::vector<uint32_t> times;
  const uint32_t start = millis();
  while (millis() - start < 1600) {
    this->uart_.tx.clear();
    // Taken before and after the pass, so a slow host can't make a gap look shorter than it was
    const uint32_t before = millis();
    this->sut_.loop();
    if (!this->uart_.tx.empty()) {
      sent.push_back(this->tx_());
      if (!times.empty()) {
        EXPECT_GE(millis() - times.back(), SENDER_GAP_MS);
      }
      times.push_back(before);
    }
    delay(5);  // NOLINT - test only
  }
  // The yaml may not answer a question of the visitor
  EXPECT_EQ(sent, (std::vector<std::string>{"\n", "emonunlock\n", "a230\n", "#\n", "t\n"}));
}

TEST_F(EmonTxSharedTest, PartialCommandOfADepartedClientNeverRuns) {
  this->subscribe_(CLIENT_A);
  this->visitor_write_("e");
  this->unsubscribe_(CLIENT_A);
  this->subscribe_(CLIENT_B);
  this->visitor_write_("\n");
  this->sut_.loop();
  EXPECT_EQ(this->tx_(), "");
}

TEST_F(EmonTxSharedTest, QueuedCommandOfADepartedClientIsDropped) {
  const WarningLog log;
  this->subscribe_(CLIENT_A);
  this->visitor_write_("e\na230\n");
  this->sut_.send_command("t");
  this->unsubscribe_(CLIENT_A);
  this->subscribe_(CLIENT_B);
  this->sut_.loop();
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "t\n");
  EXPECT_EQ(log.count("Not sending command, its client has left: e"), 1u);
  EXPECT_EQ(log.count("Not sending command, its client has left: a230"), 1u);
  EXPECT_EQ(log.count("Not sending command"), 2u);
}

TEST_F(EmonTxSharedTest, StagedCommandOfADepartedClientIsDropped) {
  const WarningLog log;
  this->subscribe_(CLIENT_A);
  this->sut_.send_command("t");
  this->visitor_write_("e\n");
  this->sut_.loop();
  this->gaps_(1);
  ASSERT_EQ(this->tx_(), "t\n#\n");
  this->unsubscribe_(CLIENT_A);
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "t\n#\n");
  EXPECT_EQ(log.count("Not sending command, its client has left: e"), 1u);
}

TEST_F(EmonTxSharedTest, RejectedLineWarnsOnceUntilACommand) {
  const WarningLog log;
  const std::string warning = "Dropping a line of the serial client";
  this->subscribe_(CLIENT_A);
  this->visitor_write_(std::string(COMMAND_MAX_LENGTH + 1, 'a'));
  EXPECT_EQ(log.count(warning), 1u);
  this->visitor_write_("\ne\by\n\n");
  EXPECT_EQ(log.count(warning), 1u);
  this->visitor_write_("l\n");
  EXPECT_EQ(log.count(warning), 1u);
  this->visitor_write_("e\by\n");
  EXPECT_EQ(log.count(warning), 2u);

  // The next client has not been told yet
  this->unsubscribe_(CLIENT_A);
  this->subscribe_(CLIENT_B);
  this->visitor_write_("\b");
  EXPECT_EQ(log.count(warning), 3u);
}

// The client before opened a question, which the first command of the next one must not answer
TEST_F(EmonTxSharedTest, NextClientsFirstCommandGetsTheCancelLine) {
  this->subscribe_(CLIENT_A);
  this->visitor_write_("e\n");
  this->sut_.loop();
  this->unsubscribe_(CLIENT_A);
  this->subscribe_(CLIENT_B);
  this->visitor_write_("ye1 0\n");
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "e\n#\nye1 0\n");
}

TEST_F(EmonTxSharedTest, SameConnectionResubscribingKeepsItsCommand) {
  this->subscribe_(CLIENT_A);
  this->visitor_write_("t\na2");
  this->unsubscribe_(CLIENT_A);
  this->subscribe_(CLIENT_A);
  this->visitor_write_("30\n");
  this->sut_.loop();
  this->gaps_(1);
  EXPECT_EQ(this->tx_(), "t\na230\n");
}

TEST_F(EmonTxSharedTest, VisitorCommandsDroppedWhilePaused) {
  const WarningLog log;
  this->subscribe_(CLIENT_A);
  this->visitor_write_("a2");
  this->pause_();
  this->visitor_write_("3");
  this->visitor_write_("0\nt\nye");
  this->resume_();
  this->visitor_write_("1 5\n");  // the tail of a command cut by the resume
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "");
  EXPECT_EQ(log.count("Dropping commands of the serial client"), 1u);

  // Cut by the pause, with nothing written during it
  this->visitor_write_("y");
  this->pause_();
  this->resume_();
  this->visitor_write_("e1 5\nl\n");
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "l\n");

  // The next pause warns again
  this->pause_();
  this->visitor_write_("t\n");
  EXPECT_EQ(log.count("Dropping commands of the serial client"), 2u);
}

TEST_F(EmonTxSharedTest, QueueEmptiedOnPause) {
  const WarningLog log;
  this->sut_.send_command("a230");
  this->sut_.send_command("t");
  this->pause_();
  EXPECT_EQ(log.count("Not sending command, UART is paused: a230"), 1u);
  EXPECT_EQ(log.count("Not sending command, UART is paused: t"), 1u);
  this->sut_.loop();
  EXPECT_EQ(log.count("Not sending command"), 2u);
  this->resume_();
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "");
}

TEST_F(EmonTxSharedTest, QueueEmptiedOnClaim) {
  const WarningLog log;
  this->sut_.send_command("a230");
  this->sut_.send_command("t");
  ASSERT_TRUE(this->sut_.try_claim_uart());
  this->sut_.loop();
  EXPECT_EQ(log.count("Not sending command, UART is paused: a230"), 1u);
  EXPECT_EQ(log.count("Not sending command, UART is paused: t"), 1u);
  this->sut_.release_uart();
  this->sut_.loop();
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "");
}

// Resumed and paused again with no loop() in between, e.g. by one automation
TEST_F(EmonTxSharedTest, CommandsBetweenTwoPausesAreDropped) {
  const WarningLog log;
  this->subscribe_(CLIENT_A);
  this->pause_();
  this->sut_.set_paused(false);
  this->sut_.send_command("t");
  this->visitor_write_("ye");
  this->pause_();
  this->sut_.loop();
  EXPECT_EQ(log.count("Not sending command, UART is paused: t"), 1u);
  EXPECT_EQ(log.count("Not sending command"), 1u);
  this->resume_();
  this->visitor_write_("1 5\n");
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "");
}

// The hub must stop at once, also when an on_data automation pauses it in the middle of a pass
TEST_F(EmonTxSharedTest, NothingSentAfterAPauseInTheSamePass) {
  this->sut_.add_on_data_callback([this](StringRef) { this->sut_.set_paused(true); });
  this->sut_.send_command("t");
  this->receive_("MSG:1\r\n");
  EXPECT_EQ(this->tx_(), "");
}

// The client is told once per pause, like the log
TEST_F(EmonTxSharedTest, ClientToldOnceThatCommandsAreDropped) {
  const std::string notice = std::string(VISITOR_DROP_NOTICE) + "\r\n";
  this->subscribe_(CLIENT_A);
  this->pause_();
  EXPECT_EQ(this->visitor_rx_(), "");  // nothing while the client only listens
  this->visitor_write_("t\n");
  this->visitor_write_("l\n");
  EXPECT_EQ(this->visitor_rx_(), notice);
  this->resume_();
  this->pause_();
  this->visitor_write_("t\n");
  EXPECT_EQ(this->visitor_rx_(), notice);
}

TEST_F(EmonTxSharedTest, BlockedClientToldOnceThatCommandsAreDropped) {
  this->subscribe_(CLIENT_A);
  this->sut_.set_visitors_blocked(true);
  EXPECT_EQ(this->visitor_rx_(), "");
  this->visitor_write_("t\n");
  this->visitor_write_("l\n");
  EXPECT_EQ(this->visitor_rx_(), std::string(VISITOR_DROP_NOTICE) + "\r\n");
  this->sut_.set_visitors_blocked(false);
  this->visitor_write_("l\n");
  this->gaps_(1);
  EXPECT_EQ(this->visitor_rx_(), "");
  EXPECT_EQ(this->tx_(), "l\n");
}

TEST_F(EmonTxSharedTest, BlockedVisitorsWriteNothing) {
  const WarningLog log;
  this->subscribe_(CLIENT_A);
  this->visitor_write_("t\na2");
  this->sut_.set_visitors_blocked(true);
  EXPECT_EQ(log.count("Not sending command, the serial client is blocked: t"), 1u);
  this->visitor_write_("30\ne\ny\nye");
  this->sut_.loop();
  this->gaps_(1);
  this->sut_.set_visitors_blocked(false);
  this->visitor_write_("1 5\n");
  this->gaps_(1);
  EXPECT_EQ(this->tx_(), "");
  this->visitor_write_("l\n");
  this->gaps_(1);
  EXPECT_EQ(this->tx_(), "l\n");
}

// The 'y' is written after the block, but the question is from before it
TEST_F(EmonTxSharedTest, QuestionFromBeforeABlockIsCancelled) {
  this->subscribe_(CLIENT_A);
  this->visitor_write_("e\n");
  this->sut_.loop();
  this->sut_.set_visitors_blocked(true);
  this->sut_.set_visitors_blocked(false);
  this->visitor_write_("y\n");
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "e\n#\ny\n");
}

TEST_F(EmonTxSharedTest, YamlCommandsStillSentWhileVisitorsBlocked) {
  this->sut_.send_command("a230");
  this->sut_.set_visitors_blocked(true);
  this->sut_.send_command("t");
  this->sut_.loop();
  this->gaps_(1);
  EXPECT_EQ(this->tx_(), "a230\nt\n");
}

// A logger.on_message automation blocks the visitors, or pauses the hub, from a warning about the same write
TEST_F(EmonTxSharedTest, BlockOrPauseWithinAWriteDropsTheRest) {
  const std::vector<std::pair<std::string, std::function<void(bool)>>> stops = {
      {"it is blocked", [this](bool stop) { this->sut_.set_visitors_blocked(stop); }},
      {"UART is paused", [this](bool stop) { this->sut_.set_paused(stop); }},
  };
  for (const auto &[reason, set_stopped] : stops) {
    SCOPED_TRACE(reason);
    WarningLog log;
    log.on_message = [&set_stopped = set_stopped](const std::string &message) {
      if (message.find("Dropping a line of the serial client") != std::string::npos)
        set_stopped(true);
    };
    this->subscribe_(CLIENT_A);
    this->uart_.tx.clear();
    this->visitor_write_("l\ne\bx\nt\nye");
    EXPECT_EQ(log.count("Dropping commands of the serial client, " + reason), 1u);
    // No loop() before the end of the pause, which would drop the queue
    set_stopped(false);
    this->visitor_write_("1 5\n");  // the tail of a command cut by the stop
    this->sut_.loop();
    this->gaps_(3);
    EXPECT_EQ(count_of(this->tx_(), "t\n"), 0u);
    EXPECT_EQ(count_of(this->tx_(), "5\n"), 0u);
    this->unsubscribe_(CLIENT_A);
    this->sut_.loop();
  }
}

TEST_F(EmonTxSharedTest, FullQueueWarnsOnce) {
  const WarningLog log;
  this->subscribe_(CLIENT_A);
  std::string commands;
  std::string expected;
  for (uint32_t i = 0; i < 20; i++) {
    const std::string command = std::string("a") + static_cast<char>('a' + i) + "\n";
    commands += command;
    if (i < COMMAND_QUEUE_DEPTH)
      expected += command;
  }
  this->visitor_write_(commands);
  EXPECT_EQ(log.count("Command queue full, dropping: ai"), 1u);
  EXPECT_EQ(log.count("Command queue full"), 1u);
  this->sut_.loop();
  this->gaps_(COMMAND_QUEUE_DEPTH);
  EXPECT_EQ(this->tx_(), expected);

  this->visitor_write_(commands);
  EXPECT_EQ(log.count("Command queue full"), 2u);
}

TEST_F(EmonTxSharedTest, YamlCommandWithALineEndIsDropped) {
  const WarningLog log;
  this->sut_.send_command("e\ny");
  this->sut_.send_command(std::string(COMMAND_MAX_LENGTH + 1, 'a'));
  this->sut_.loop();
  this->gaps_(1);
  EXPECT_EQ(this->tx_(), "");
  EXPECT_EQ(log.count("Not sending malformed command"), 2u);
  EXPECT_EQ(log.count("Command queue full"), 0u);
}

TEST_F(EmonTxSharedTest, YamlCommandAfterAVisitorCommandGetsTheCancelLine) {
  this->subscribe_(CLIENT_A);
  this->visitor_write_("e\n");
  this->sut_.loop();
  this->sut_.send_command("ye1 0");
  this->gaps_(1);
  EXPECT_EQ(this->tx_(), "e\n#\n");
  this->gaps_(1);
  EXPECT_EQ(this->tx_(), "e\n#\nye1 0\n");
}

TEST_F(EmonTxSharedTest, WorksWithoutVersionSupport) {
  this->sut_.setup();
  this->subscribe_(CLIENT_A);
  this->visitor_write_("l\n");
  this->receive_("MSG:50\r\nMSG:1\r\nMSG:2\r\nMSG:3\r\n");
  this->pause_();
  this->resume_();
  this->sut_.set_visitors_blocked(true);
  this->sut_.set_visitors_blocked(false);
  this->sut_.send_command("t");
  this->gaps_(3);
  EXPECT_EQ(this->tx_(), "l\n#\nt\n");
}

TEST_F(EmonTxSharedTest, AlwaysUnlockSurvivesAFullQueueAndAPause) {
  this->sut_.set_lock_on_reboot(LockOnReboot::LOCK_ON_REBOOT_ALWAYS);
  for (size_t i = 0; i < COMMAND_QUEUE_DEPTH; i++)
    this->sut_.send_command("t");
  this->sut_.setup();
  this->sut_.loop();
  EXPECT_EQ(this->tx_(), "\n");
  this->pause_();
  this->gaps_(1);
  this->resume_();
  this->gaps_(3);
  EXPECT_EQ(this->tx_(), "\n\nemonunlock\n");
}

TEST_F(EmonTxSharedAutoTest, FirstVersionRequestIsLineFeedGapV) {
  this->subscribe_(CLIENT_A);
  this->sut_.setup();
  this->sut_.loop();
  this->visitor_write_("l\n");
  this->sut_.loop();
  EXPECT_EQ(this->tx_(), "\n");
  this->gaps_(1);
  EXPECT_EQ(this->tx_(), "\nv\n");
  this->gaps_(1);
  EXPECT_EQ(this->tx_(), "\nv\nl\n");
}

TEST_F(EmonTxSharedAutoTest, SupportedFirmwareUnlockedOnce) {
  this->report_version_("v1.2.0");
  this->gaps_(1);
  EXPECT_EQ(this->tx_(), "emonunlock\n");
  this->report_version_("v1.2.0");
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "emonunlock\n");
}

// E.g. of a boot banner, which goes on after the version line
TEST_F(EmonTxSharedAutoTest, UnlockWaitsForTheRestOfTheReply) {
  this->report_version_("v1.2.0");
  EXPECT_EQ(this->tx_(), "");
  run_timers(COMMAND_GAP_MS - 50);
  this->sut_.loop();
  EXPECT_EQ(this->tx_(), "");
  // Another version line starts the wait again
  this->report_version_("v1.2.0");
  run_timers(COMMAND_GAP_MS - 50);
  this->sut_.loop();
  EXPECT_EQ(this->tx_(), "");
  run_timers(50);
  this->sut_.loop();
  EXPECT_EQ(this->tx_(), "emonunlock\n");
}

// A still locked emonTx would refuse the command
TEST_F(EmonTxSharedAutoTest, QueueWaitsForTheUnlock) {
  this->sut_.setup();
  this->sut_.send_command("t");
  this->sut_.loop();
  this->gaps_(1);
  ASSERT_EQ(this->tx_(), "\nv\n");
  run_timers(100);
  this->report_version_("v1.2.0");
  // Behind the gap after the 'v', but not behind the wait after the version line
  run_timers(COMMAND_GAP_MS - 50);
  this->sut_.loop();
  EXPECT_EQ(this->tx_(), "\nv\n");
  run_timers(50);
  this->sut_.loop();
  EXPECT_EQ(this->tx_(), "\nv\nemonunlock\n");
  this->gaps_(1);
  EXPECT_EQ(this->tx_(), "\nv\nemonunlock\nt\n");

  // Unlocked once, so another version line holds nothing back
  run_timers(SENDER_GAP_MS + 10);
  this->sut_.send_command("l");
  this->report_version_("v1.2.0");
  EXPECT_EQ(this->tx_(), "\nv\nemonunlock\nt\nl\n");
}

TEST_F(EmonTxSharedAutoTest, QueueDoesNotWaitWithoutLockSupport) {
  this->sut_.setup();
  this->sut_.send_command("t");
  this->sut_.loop();
  this->gaps_(1);
  run_timers(100);
  this->report_version_("v1.1.1");
  EXPECT_EQ(this->tx_(), "\nv\n");  // the gap after the 'v'
  run_timers(COMMAND_GAP_MS - 50);
  this->sut_.loop();
  EXPECT_EQ(this->tx_(), "\nv\nt\n");
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "\nv\nt\n");
}

// The command already waits behind its cancel line when the version line comes
TEST_F(EmonTxSharedAutoTest, StagedCommandWaitsForTheUnlock) {
  this->subscribe_(CLIENT_A);
  this->sut_.send_command("z");
  this->visitor_write_("l\n");
  this->sut_.loop();
  this->gaps_(1);
  ASSERT_EQ(this->tx_(), "z\n#\n");
  run_timers(100);
  this->report_version_("v1.2.0");
  run_timers(COMMAND_GAP_MS - 50);
  this->sut_.loop();
  EXPECT_EQ(this->tx_(), "z\n#\n");
  run_timers(50);
  this->sut_.loop();
  EXPECT_EQ(this->tx_(), "z\n#\nemonunlock\n");
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "z\n#\nemonunlock\nl\n");
}

// A restart owes a version request, and a boot banner reports the version before that is sent
TEST_F(EmonTxSharedAutoTest, StagedCommandKeptBehindAVersionRequest) {
  this->subscribe_(CLIENT_A);
  this->receive_("MSG:50\n");
  this->sut_.send_command("z");
  this->visitor_write_("l\n");
  this->sut_.loop();
  this->gaps_(1);
  ASSERT_EQ(this->tx_(), "z\n#\n");
  this->receive_("MSG:1\n");
  this->report_version_("v1.2.0");
  this->gaps_(4);
  // The '#' already ended any pending input, so no line feed before the 'v'
  EXPECT_EQ(this->tx_(), "z\n#\nv\nemonunlock\nl\n");
}

TEST_F(EmonTxSharedAutoTest, HoldEndsWithAnOlderVersion) {
  this->sut_.send_command("t");
  this->report_version_("v1.2.0");
  EXPECT_EQ(this->tx_(), "");
  run_timers(100);
  this->report_version_("v1.1.1");
  EXPECT_EQ(this->tx_(), "t\n");
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "t\n");
}

TEST_F(EmonTxSharedAutoTest, HoldEndsWithARestart) {
  this->receive_("MSG:50\n");
  this->sut_.send_command("t");
  this->report_version_("v1.2.0");
  EXPECT_EQ(this->tx_(), "");
  run_timers(100);
  this->receive_("MSG:1\n");
  // The hub's own work is not held, and without a reply the queue goes on
  EXPECT_EQ(this->tx_(), "\n");
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "\nv\nt\n");
}

// The version line comes in the very pass that would send the unlock staged behind its cancel line
TEST_F(EmonTxSharedAutoTest, StagedUnlockWaitsForANewReply) {
  this->sut_.send_command("t");
  this->sut_.loop();
  this->report_version_("v1.2.0");
  this->gaps_(1);
  ASSERT_EQ(this->tx_(), "t\n#\n");
  run_timers(SENDER_GAP_MS + 10);
  this->report_version_("v1.2.0");
  EXPECT_EQ(this->tx_(), "t\n#\n");
  this->gaps_(1);
  EXPECT_EQ(this->tx_(), "t\n#\nemonunlock\n");
}

// Firmware before v1.2.0 reads "emon..." as the bootloader command
TEST_F(EmonTxSharedAutoTest, OlderFirmwareGetsNoUnlock) {
  this->report_version_("v1.1.1");
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "");
}

// The unlock already waits behind its cancel line when the version turns out to be an older one
TEST_F(EmonTxSharedAutoTest, WaitingUnlockDroppedWithoutLockSupport) {
  this->sut_.send_command("t");
  this->sut_.loop();
  this->report_version_("v1.2.0");
  this->gaps_(1);
  ASSERT_EQ(this->tx_(), "t\n#\n");
  this->report_version_("v1.1.1");
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "t\n#\n");
}

// MSG going back means a restart, perhaps with other firmware
TEST_F(EmonTxSharedAutoTest, DueUnlockCancelledByARestart) {
  this->receive_("MSG:50\n");
  this->sut_.send_command("t");
  this->sut_.loop();
  this->report_version_("v1.2.0");
  ASSERT_EQ(this->tx_(), "t\n");  // the unlock waits for the gap
  this->receive_("MSG:1\n");
  this->gaps_(4);
  EXPECT_EQ(this->tx_(), "t\n#\nv\n");
  this->report_version_("v1.2.0");
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "t\n#\nv\nemonunlock\n");
}

TEST_F(EmonTxSharedAutoTest, StagedUnlockCancelledByARestart) {
  this->receive_("MSG:50\n");
  this->sut_.send_command("t");
  this->sut_.loop();
  this->report_version_("v1.2.0");
  this->gaps_(1);
  ASSERT_EQ(this->tx_(), "t\n#\n");  // the unlock waits behind its cancel line
  this->receive_("MSG:1\n");
  this->gaps_(4);
  EXPECT_EQ(this->tx_(), "t\n#\n\nv\n");
  this->report_version_("v1.2.0");
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "t\n#\n\nv\nemonunlock\n");
}

TEST_F(EmonTxSharedAutoTest, UnblockOwesAVersionRequest) {
  this->report_version_("v1.2.0");
  this->gaps_(1);
  ASSERT_EQ(this->tx_(), "emonunlock\n");
  this->sut_.set_visitors_blocked(true);
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "emonunlock\n");
  this->sut_.set_visitors_blocked(false);
  this->gaps_(3);
  EXPECT_EQ(this->tx_(), "emonunlock\n\nv\n");
}

TEST_F(EmonTxSharedAutoTest, RetryFramesCountFromTheRealSend) {
  this->sut_.setup();
  this->sut_.loop();
  this->receive_("MSG:10\nMSG:11\nMSG:12\nMSG:13\nMSG:14\nMSG:15\n");
  this->gaps_(1);
  ASSERT_EQ(this->tx_(), "\nv\n");

  uint32_t msg = 16;
  for (size_t attempt = 2; attempt <= 3; attempt++) {
    this->receive_(numbered_line(msg++) + "\n");
    this->gaps_(2);
    EXPECT_EQ(count_of(this->tx_(), "v\n"), attempt - 1);
    this->receive_(numbered_line(msg++) + "\n");
    // Behind the gap of the retry's line feed
    this->receive_(numbered_line(msg++) + "\n");
    this->gaps_(2);
    EXPECT_EQ(count_of(this->tx_(), "v\n"), attempt);
  }
  // Three attempts in all
  for (size_t i = 0; i < 4; i++)
    this->receive_(numbered_line(msg++) + "\n");
  this->gaps_(2);
  EXPECT_EQ(this->tx_(), "\nv\n\nv\n\nv\n");
}

TEST_F(EmonTxSharedAutoTest, RetryWaitsForAQuietVisitor) {
  this->subscribe_(CLIENT_A);
  this->sut_.setup();
  this->sut_.loop();
  this->gaps_(1);
  this->visitor_write_("e\n");
  this->gaps_(1);
  const uint32_t sent_at = millis();
  ASSERT_EQ(this->tx_(), "\nv\ne\n");
  this->receive_("MSG:10\nMSG:11\n");
  while (millis() - sent_at < VISITOR_QUIET_MS - 600)
    this->gaps_(1);
  EXPECT_EQ(this->tx_(), "\nv\ne\n");
  this->gaps_(5);
  EXPECT_EQ(this->tx_(), "\nv\ne\n#\nv\n");
}

TEST_F(EmonTxSharedAutoTest, RetryWaitsTenSecondsAtMostForABusyVisitor) {
  this->subscribe_(CLIENT_A);
  this->sut_.setup();
  this->sut_.loop();
  this->visitor_write_("l\n");
  this->gaps_(2);
  ASSERT_EQ(this->tx_(), "\nv\nl\n");
  this->receive_("MSG:10\nMSG:11\n");
  const uint32_t due_at = millis();
  while (millis() - due_at < VERSION_RETRY_MAX_WAIT_MS - 1200) {
    this->visitor_write_("l\n");
    this->gaps_(4);
  }
  EXPECT_EQ(count_of(this->tx_(), "v\n"), 1u);
  this->visitor_write_("l\n");
  this->gaps_(7);
  EXPECT_EQ(count_of(this->tx_(), "#\nv\n"), 1u);
}

TEST_F(EmonTxSharedAutoTest, UnlockAfterAFreshReplyOnly) {
  this->sut_.send_command("t");
  this->sut_.loop();
  this->report_version_("v1.2.0");
  ASSERT_EQ(this->tx_(), "t\n");  // the unlock waits for the gap
  this->pause_();
  this->gaps_(1);
  this->resume_();
  this->gaps_(3);
  EXPECT_EQ(this->tx_(), "t\n#\nv\n");
  this->report_version_after_resume_("v1.2.0");
  this->gaps_(3);
  EXPECT_EQ(this->tx_(), "t\n#\nv\nemonunlock\n");
}

TEST_F(EmonTxSharedAutoTest, NoUnlockAfterADowngradeDuringAPause) {
  this->sut_.send_command("t");
  this->sut_.loop();
  this->report_version_("v1.2.0");
  this->pause_();
  this->gaps_(1);
  this->resume_();
  this->gaps_(2);
  this->report_version_after_resume_("v1.1.1");
  this->gaps_(3);
  EXPECT_EQ(this->tx_(), "t\n#\nv\n");
}

TEST_F(EmonTxSharedAutoTest, VersionOwedAcrossAPause) {
  this->sut_.setup();
  this->sut_.loop();
  ASSERT_EQ(this->tx_(), "\n");
  this->pause_();
  this->gaps_(1);
  EXPECT_EQ(this->tx_(), "\n");
  this->resume_();
  this->gaps_(3);
  EXPECT_EQ(this->tx_(), "\n\nv\n");
}

// The hub's own command opens no question, so only the gap is left to wait
TEST_F(EmonTxSharedTest, ShutdownLocksAfterTheGap) {
  this->sut_.set_lock_on_reboot(LockOnReboot::LOCK_ON_REBOOT_ALWAYS);
  this->sut_.setup();
  this->sut_.loop();
  this->gaps_(1);
  ASSERT_EQ(this->tx_(), "\nemonunlock\n");
  EXPECT_CALL(this->uart_, flush()).Times(1);
  const uint32_t took = this->shutdown_();
  EXPECT_EQ(this->tx_(), "\nemonunlock\nemonlock\n");
  EXPECT_GE(took, 220u);
  EXPECT_LE(took, 320u);
}

TEST_F(EmonTxSharedTest, ShutdownCancelsAnOpenQuestionFirst) {
  this->sut_.set_lock_on_reboot(LockOnReboot::LOCK_ON_REBOOT_ALWAYS);
  this->subscribe_(CLIENT_A);
  this->visitor_write_("e\n");
  this->sut_.loop();
  EXPECT_CALL(this->uart_, flush()).Times(1);
  const uint32_t took = this->shutdown_();
  EXPECT_EQ(this->tx_(), "e\n#\nemonlock\n");
  EXPECT_GE(took, 490u);
  EXPECT_LE(took, 590u);
}

// The gap is over, but the question lasts longer
TEST_F(EmonTxSharedTest, ShutdownCancelsAYamlQuestionAfterTheGap) {
  this->sut_.set_lock_on_reboot(LockOnReboot::LOCK_ON_REBOOT_ALWAYS);
  this->sut_.send_command("z");
  this->sut_.loop();
  this->gaps_(1);
  EXPECT_CALL(this->uart_, flush()).Times(1);
  const uint32_t took = this->shutdown_();
  EXPECT_EQ(this->tx_(), "z\n#\nemonlock\n");
  EXPECT_GE(took, 270u);
  EXPECT_LE(took, 320u);
}

TEST_F(EmonTxSharedTest, ShutdownDropsTheQueue) {
  const WarningLog log;
  this->sut_.set_lock_on_reboot(LockOnReboot::LOCK_ON_REBOOT_ALWAYS);
  this->subscribe_(CLIENT_A);
  this->visitor_write_("l\n");
  this->sut_.send_command("t");
  EXPECT_CALL(this->uart_, flush()).Times(1);
  this->sut_.on_shutdown();
  EXPECT_EQ(log.count("Not sending command, shutting down: l"), 1u);
  EXPECT_EQ(log.count("Not sending command, shutting down: t"), 1u);
  this->visitor_write_("a230\n");
  this->sut_.send_command("z");
  EXPECT_EQ(log.count("Not sending command, shutting down: a230"), 1u);
  EXPECT_EQ(log.count("Not sending command, shutting down: z"), 1u);
  EXPECT_EQ(log.count("Not sending command"), 4u);
  this->gaps_(3);
  EXPECT_EQ(this->tx_(), "emonlock\n");
}

TEST_F(EmonTxSharedTest, ShutdownDropsAStagedCommand) {
  const WarningLog log;
  this->subscribe_(CLIENT_A);
  this->sut_.send_command("z");
  this->visitor_write_("l\n");
  this->sut_.loop();
  this->gaps_(1);
  ASSERT_EQ(this->tx_(), "z\n#\n");
  this->sut_.on_shutdown();
  EXPECT_EQ(log.count("Not sending command, shutting down: l"), 1u);
  EXPECT_EQ(log.count("Not sending command"), 1u);
}

// Also without a lock, and the hub's own work stops too
TEST_F(EmonTxSharedAutoTest, NothingSentAfterShutdown) {
  const WarningLog log;
  this->subscribe_(CLIENT_A);
  this->sut_.setup();
  this->sut_.send_command("t");
  EXPECT_CALL(this->uart_, flush()).Times(0);
  this->sut_.on_shutdown();
  this->visitor_write_("a230\n");
  this->sut_.send_command("z");
  this->gaps_(3);
  EXPECT_EQ(this->tx_(), "");
  EXPECT_EQ(log.count("Not sending command, shutting down: t"), 1u);
  EXPECT_EQ(log.count("Not sending command, shutting down: a230"), 1u);
  EXPECT_EQ(log.count("Not sending command, shutting down: z"), 1u);
}

TEST_F(EmonTxSharedTest, ShutdownWithoutRecentTrafficDoesNotWait) {
  this->sut_.set_lock_on_reboot(LockOnReboot::LOCK_ON_REBOOT_ALWAYS);
  this->sut_.send_command("e");
  this->sut_.loop();
  run_timers(QUESTION_TIMEOUT_MS);
  EXPECT_CALL(this->uart_, flush()).Times(1);
  const uint32_t took = this->shutdown_();
  EXPECT_EQ(this->tx_(), "e\nemonlock\n");
  EXPECT_LT(took, 50u);
}

// The firmware may have changed during the pause
TEST_F(EmonTxSharedTest, NoLockAfterAnUnhandledPause) {
  const WarningLog log;
  this->sut_.set_lock_on_reboot(LockOnReboot::LOCK_ON_REBOOT_ALWAYS);
  this->pause_();
  this->sut_.set_paused(false);
  EXPECT_CALL(this->uart_, flush()).Times(0);
  this->sut_.on_shutdown();
  EXPECT_EQ(this->tx_(), "");
  EXPECT_EQ(log.count("Not locking emonTx before shutdown, its firmware may have changed during the pause"), 1u);
}

// set_paused() may come from another task while on_shutdown() waits
TEST_F(EmonTxSharedTest, NoLockAfterAPauseDuringTheWait) {
  class PausingUART : public MockUARTComponent {
   public:
    explicit PausingUART(EmonTx *emontx) : emontx_(emontx) {}
    void write_array(const uint8_t *data, size_t len) override {
      MockUARTComponent::write_array(data, len);
      if (data[0] == '#')
        this->emontx_->set_paused(true);
    }

   protected:
    EmonTx *emontx_;
  } uart{&this->sut_};
  const WarningLog log;
  this->sut_.set_uart_parent(&uart);
  this->sut_.set_lock_on_reboot(LockOnReboot::LOCK_ON_REBOOT_ALWAYS);
  this->sut_.send_command("z");
  this->sut_.loop();
  EXPECT_CALL(uart, flush()).Times(0);
  this->sut_.on_shutdown();
  EXPECT_EQ(std::string(uart.tx.begin(), uart.tx.end()), "z\n#\n");
  EXPECT_EQ(log.count("Not locking emonTx before shutdown, UART is paused"), 1u);
}

TEST_F(EmonTxSharedAutoTest, SupportedFirmwareLockedAtShutdown) {
  this->report_version_("v1.2.0");
  this->gaps_(1);
  ASSERT_EQ(this->tx_(), "emonunlock\n");
  EXPECT_CALL(this->uart_, flush()).Times(1);
  this->sut_.on_shutdown();
  EXPECT_EQ(this->tx_(), "emonunlock\nemonlock\n");
}

TEST_F(EmonTxSharedAutoTest, NoLockWhileTheVersionIsOwed) {
  this->report_version_("v1.2.0");
  this->gaps_(1);
  ASSERT_EQ(this->tx_(), "emonunlock\n");
  this->sut_.set_visitors_blocked(true);
  this->sut_.set_visitors_blocked(false);
  EXPECT_CALL(this->uart_, flush()).Times(0);
  this->sut_.on_shutdown();
  EXPECT_EQ(this->tx_(), "emonunlock\n");
}

}  // namespace esphome::emontx::testing

#endif  // USE_EMONTX_SHARED_UART
