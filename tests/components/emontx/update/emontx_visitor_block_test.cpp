#ifdef USE_HOST
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "esphome/components/api/api_pb2.h"
#include "esphome/components/emontx/emontx.h"
#include "esphome/components/emontx/shared_uart.h"
#include "esphome/components/http_request/http_request.h"
#include "esphome/components/logger/logger.h"
#include "esphome/components/network/util.h"
#include "esphome/components/serial_proxy/serial_proxy.h"
#include "esphome/components/sha256/sha256.h"
#include "esphome/components/update/update_entity.h"
#ifdef USE_OTA
#include "esphome/components/ota/ota_backend.h"
#endif
#include "esphome/core/application.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "../common.h"

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#ifdef USE_EMONTX_SHARED_UART

// The updater only builds for the ESP32. Everything it shares with the rest of the test binary is included above, as
// built for the host; below, its own code runs with doubles for FreeRTOS and the flash partition.

// The part of FreeRTOS that the queue double does not have.
// NOLINTBEGIN(readability-identifier-naming) - These doubles must match the FreeRTOS API.
#define pdPASS pdTRUE
#define portMAX_DELAY UINT32_MAX
struct StaticQueue_t {};
using TaskHandle_t = void *;
enum eNotifyAction { eSetValueWithOverwrite };

namespace {
std::vector<std::unique_ptr<QueueDefinition>> queues;

// The one task a test may start. It only runs when the test says so, in one go.
struct Task {
  bool can_be_created{true};
  void (*function)(void *){nullptr};
  void *param{nullptr};
  uint32_t notification{0};
  // Stands in for the main loop while the task waits for it
  std::function<void()> on_wait;
} task;
}  // namespace

static QueueHandle_t xQueueCreateStatic(UBaseType_t length, UBaseType_t item_size, uint8_t * /*storage*/,
                                        StaticQueue_t * /*queue*/) {
  return queues.emplace_back(xQueueCreate(length, item_size)).get();
}
static BaseType_t xTaskCreate(void (*function)(void *), const char * /*name*/, uint32_t /*stack*/, void *param,
                              UBaseType_t /*priority*/, TaskHandle_t * /*handle*/) {
  if (!task.can_be_created)
    return pdFALSE;
  task.function = function;
  task.param = param;
  return pdPASS;
}
static void vTaskDelete(TaskHandle_t /*handle*/) {}
static void vTaskPrioritySet(TaskHandle_t /*handle*/, UBaseType_t /*priority*/) {}
static void xTaskNotify(TaskHandle_t /*handle*/, uint32_t value, eNotifyAction /*action*/) {
  task.notification = value;
}
static uint32_t ulTaskNotifyTake(BaseType_t /*clear*/, TickType_t /*ticks*/) {
  task.on_wait();
  return task.notification;
}
// NOLINTEND(readability-identifier-naming)

#define USE_ESP32
// NOLINTBEGIN(bugprone-suspicious-include): exercise the ESP32-only updater on the host
#include "esphome/components/emontx/update/emontx_update.cpp"
#define TAG SAMBA_TAG  // Each of the two files has its own
#include "esphome/components/emontx/update/samba.cpp"
#undef TAG
// NOLINTEND(bugprone-suspicious-include)
#undef USE_ESP32

namespace esphome::emontx::testing {

namespace {

// Only compared, never dereferenced on the paths tested here
api::APIConnection *const CLIENT = reinterpret_cast<api::APIConnection *>(0x1);  // NOLINT

constexpr const char *URL = "http://example.com/emon32.bin";

class FirmwareContainer : public http_request::HttpContainer {
 public:
  explicit FirmwareContainer(const std::vector<uint8_t> &firmware) : firmware_(firmware) {
    this->status_code = 200;
    this->content_length = firmware.size();
  }
  int read(uint8_t *buf, size_t max_len) override {
    const size_t len = std::min(max_len, this->firmware_.size() - this->bytes_read_);
    std::copy_n(this->firmware_.begin() + this->bytes_read_, len, buf);
    this->bytes_read_ += len;
    return static_cast<int>(len);
  }
  void end() override {}

 protected:
  std::vector<uint8_t> firmware_;
};

// Serves `firmware`, or fails while that is empty
class FirmwareServer : public http_request::HttpRequestComponent {
 public:
  std::vector<uint8_t> firmware;

 protected:
  std::shared_ptr<http_request::HttpContainer> perform(const char * /*url*/, const char * /*method*/,
                                                       const std::string & /*body*/,
                                                       const std::vector<http_request::Header> & /*request_headers*/,
                                                       const std::vector<std::string> & /*collect_headers*/,
                                                       uint32_t /*timeout_ms*/) override {
    if (this->firmware.empty())
      return nullptr;
    return std::make_shared<FirmwareContainer>(this->firmware);
  }
};

// The smallest image the updater accepts: a stack pointer at the top of the RAM and a reset vector inside the image
std::vector<uint8_t> valid_firmware() {
  std::vector<uint8_t> firmware(64, 0);
  const uint8_t vectors[] = {0x00, 0x40, 0x00, 0x20, 0x09, 0x20, 0x00, 0x00};
  std::copy(std::begin(vectors), std::end(vectors), firmware.begin());
  return firmware;
}

// Remembers when each write came
class TimedUART : public MockUARTComponent {
 public:
  struct Write {
    uint32_t at;
    std::string data;
  };
  std::vector<Write> writes;

  void write_array(const uint8_t *data, size_t len) override {
    this->writes.push_back({millis(), std::string(data, data + len)});
  }
};

// Checks the first writes and how long after the one before (the first: after `start`) each came. The clock of the
// tests only adds the time the host really takes.
void expect_writes(const std::vector<TimedUART::Write> &writes, uint32_t start,
                   const std::vector<std::pair<uint32_t, std::string>> &expected) {
  ASSERT_GE(writes.size(), expected.size());
  uint32_t before = start;
  for (size_t i = 0; i < expected.size(); i++) {
    SCOPED_TRACE(i);
    EXPECT_EQ(writes[i].data, expected[i].second);
    EXPECT_GE(writes[i].at - before, expected[i].first);
    EXPECT_LE(writes[i].at - before, expected[i].first + 40);
    before = writes[i].at;
  }
}

class EmonTxVisitorBlock : public ::testing::Test {
 protected:
  void SetUp() override {
    task = {};
    task.on_wait = [this]() { this->update_.loop(); };
    this->sut_.set_uart_parent(&this->uart_);
    this->sut_.set_shared_uart(&this->shared_);
    this->sut_.set_serial_proxy(&this->proxy_);
    this->proxy_.set_uart_parent(&this->shared_);
    this->proxy_.call();  // setup()
    ASSERT_EQ(this->proxy_.serial_proxy_request(CLIENT, api::enums::SERIAL_PROXY_REQUEST_TYPE_SUBSCRIBE),
              serial_proxy::SerialProxyResult::SERIAL_PROXY_RESULT_OK);
    this->update_.set_emontx(&this->sut_);
    this->update_.set_http_request_parent(&this->server_);
    this->update_.set_bootloader_timeout(5000);
    this->update_.setup();
    this->events_ = queues.back().get();
  }

  void TearDown() override {
    // Gives the update lock back, which all instances share
    if (this->update_.state == update::UPDATE_STATE_INSTALLING)
      this->finish_(FlashEvent::KIND_ABORTED);
    cancel_timers(&this->sut_);
    queues.clear();
  }

  // The main loop, for long enough to send all that is due
  void run_hub_() {
    for (size_t i = 0; i < 5; i++) {
      run_timers(SENDER_GAP_MS + 10);
      this->sut_.loop();
    }
  }

  std::string take_tx_() {
    std::string tx(this->uart_.tx.begin(), this->uart_.tx.end());
    this->uart_.tx.clear();
    return tx;
  }

  // What reaches the emonTx when the visitor writes `data`
  std::string visitor_sends_(const std::string &data) {
    this->shared_.write_array(reinterpret_cast<const uint8_t *>(data.data()), data.size());
    this->run_hub_();
    return this->take_tx_();
  }

  bool start_() { return this->update_.start_flash(URL, nullptr); }

  // The whole flash task, and the main loop that handles what it posted
  void run_task_() {
    task.function(task.param);
    this->update_.loop();
  }

  // What the main loop gets from a task that ends this way
  void finish_(FlashEvent::Kind kind) {
    const FlashEvent event{kind, 0, LOG_STR("test")};
    ASSERT_EQ(xQueueSend(this->events_, &event, 0), pdTRUE);
    this->update_.loop();
  }

  MockUARTComponent uart_;
  EmonTx sut_;
  SharedUART shared_{&sut_};
  serial_proxy::SerialProxy proxy_;
  FirmwareServer server_;
  EmonTxUpdate update_;
  QueueHandle_t events_{nullptr};
};

}  // namespace

TEST_F(EmonTxVisitorBlock, AcceptedInstallBlocksVisitors) {
  // One command still in the queue, and one half written
  const std::string pending = "t\na2";
  this->shared_.write_array(reinterpret_cast<const uint8_t *>(pending.data()), pending.size());
  ASSERT_TRUE(this->start_());
  EXPECT_EQ(this->visitor_sends_("30\ne\ny\n"), "");
  // The yaml is not a visitor
  this->sut_.send_command("l");
  this->run_hub_();
  EXPECT_EQ(this->take_tx_(), "l\n");
  // A second start is refused and leaves the block in place
  EXPECT_FALSE(this->start_());
  EXPECT_EQ(this->visitor_sends_("e\ny\n"), "");
}

// A logger.on_message automation starts another flash of the same emonTx as soon as it can. That one would lose its
// block of the visitors to the end of the first.
TEST_F(EmonTxVisitorBlock, NoOtherFlashBeforeTheUnblock) {
  EmonTxUpdate other;
  other.set_emontx(&this->sut_);
  other.set_http_request_parent(&this->server_);
  other.setup();

  // Restored on every way out of the test
  struct LoggerRestorer {
    logger::Logger *previous{logger::global_logger};
    ~LoggerRestorer() { logger::global_logger = this->previous; }
  } restorer;
  logger::Logger logger{0};
  logger.pre_setup();
  logger.set_log_level(ESPHOME_LOG_LEVEL_WARN);
  size_t tries = 0;
  size_t accepted = 0;
  bool trying = false;
  logger.add_log_callback([&](uint8_t, const char *, const char *, size_t) {
    if (trying)
      return;
    trying = true;
    task.can_be_created = true;
    tries++;
    if (other.start_flash(URL, nullptr))
      accepted++;
    trying = false;
  });

  // The task could not be created
  task.can_be_created = false;
  EXPECT_FALSE(this->start_());
  EXPECT_GT(tries, 0u);
  EXPECT_EQ(accepted, 0u);

  for (const auto kind : {FlashEvent::KIND_ABORTED, FlashEvent::KIND_FAILED_UNTOUCHED, FlashEvent::KIND_FAILED,
                          FlashEvent::KIND_SUCCEEDED}) {
    SCOPED_TRACE(static_cast<int>(kind));
    trying = true;  // not while the first one starts
    // A set error is not logged again, a cleared one is
    if (kind == FlashEvent::KIND_SUCCEEDED) {
      this->update_.status_set_error(LOG_STR("test"));
    } else {
      this->update_.status_clear_error();
    }
    ASSERT_TRUE(this->start_());
    if (kind != FlashEvent::KIND_ABORTED)
      this->finish_(FlashEvent::KIND_CLAIM_UART);
    trying = false;
    tries = 0;
    this->finish_(kind);
    EXPECT_GT(tries, 0u);
    EXPECT_EQ(accepted, 0u);
    EXPECT_NE(this->update_.state, update::UPDATE_STATE_INSTALLING);
  }
}

// An automation on the state must find the visitors blocked, and unblocked again
TEST_F(EmonTxVisitorBlock, StatePublishedAfterTheChange) {
  std::vector<std::string> seen;
  this->update_.add_on_state_callback([this, &seen]() { seen.push_back(this->visitor_sends_("a230\n")); });
  ASSERT_TRUE(this->start_());
  this->finish_(FlashEvent::KIND_ABORTED);
  ASSERT_EQ(seen.size(), 2u);
  EXPECT_EQ(seen[0], "");
  EXPECT_NE(seen[1].find("a230\n"), std::string::npos);
}

TEST_F(EmonTxVisitorBlock, RefusedInstallBlocksNothing) {
  // Paused
  this->sut_.set_paused(true);
  this->sut_.loop();
  EXPECT_FALSE(this->start_());
  this->sut_.set_paused(false);
  this->run_hub_();
  this->take_tx_();  // the version request after a pause
  EXPECT_EQ(this->visitor_sends_("a1\n"), "a1\n");

  // Malformed checksum
  EXPECT_FALSE(this->update_.start_flash_hex(URL, "12"));
  EXPECT_EQ(this->visitor_sends_("a2\n"), "a2\n");

  // Nothing on offer
  this->update_.perform(false);
  EXPECT_EQ(this->visitor_sends_("a3\n"), "a3\n");

  // Not set up yet
  EmonTxUpdate too_early;
  too_early.set_emontx(&this->sut_);
  EXPECT_FALSE(too_early.start_flash(URL, nullptr));
  EXPECT_EQ(this->visitor_sends_("a4\n"), "a4\n");
}

// Two updaters, each with its own emonTx: only one flashes at a time
TEST_F(EmonTxVisitorBlock, InstallRefusedForAnotherOneBlocksNothing) {
  MockUARTComponent other_uart;
  EmonTx other_hub;  // without a shared UART
  other_hub.set_uart_parent(&other_uart);
  EmonTxUpdate other;
  other.set_emontx(&other_hub);
  other.set_http_request_parent(&this->server_);
  other.setup();
  ASSERT_TRUE(other.start_flash(URL, nullptr));

  EXPECT_FALSE(this->start_());
  EXPECT_EQ(this->visitor_sends_("a230\n"), "a230\n");

  this->run_task_();  // the download fails
  other.loop();
  EXPECT_NE(other.state, update::UPDATE_STATE_INSTALLING);
  // Without a shared UART the hub is left alone
  run_timers(COMMAND_GAP_MS + 10);
  other_hub.loop();
  EXPECT_TRUE(other_uart.tx.empty());
  cancel_timers(&other_hub);
}

TEST_F(EmonTxVisitorBlock, EveryEndUnblocks) {
  // Aborted before the bootloader, by the task itself
  ASSERT_TRUE(this->start_());
  this->run_task_();
  EXPECT_NE(this->visitor_sends_("a1\n").find("a1\n"), std::string::npos);

  // Aborted because the hub was paused during the download, by the task itself
  this->server_.firmware = valid_firmware();
  ASSERT_TRUE(this->start_());
  this->sut_.set_paused(true);
  this->run_task_();
  this->sut_.set_paused(false);
  this->run_hub_();
  EXPECT_NE(this->visitor_sends_("a2\n").find("a2\n"), std::string::npos);

  // The task could not be created
  task.can_be_created = false;
  EXPECT_FALSE(this->start_());
  task.can_be_created = true;
  EXPECT_NE(this->visitor_sends_("a3\n").find("a3\n"), std::string::npos);

  // With the UART claimed
  for (const auto kind : {FlashEvent::KIND_SUCCEEDED, FlashEvent::KIND_FAILED_UNTOUCHED, FlashEvent::KIND_FAILED}) {
    SCOPED_TRACE(static_cast<int>(kind));
    ASSERT_TRUE(this->start_());
    this->finish_(FlashEvent::KIND_CLAIM_UART);
    ASSERT_TRUE(this->sut_.is_paused());
    EXPECT_EQ(this->visitor_sends_("a4\n"), "");
    this->finish_(kind);
    EXPECT_NE(this->visitor_sends_("a5\n").find("a5\n"), std::string::npos);
  }
}

TEST_F(EmonTxVisitorBlock, EndWithoutAClaimOwesAVersionRequest) {
  ASSERT_TRUE(this->start_());
  this->run_hub_();
  ASSERT_EQ(this->take_tx_(), "");
  this->run_task_();  // the download fails
  this->run_hub_();
  EXPECT_EQ(this->take_tx_(), "\nv\n");
}

// The visitor's 'e' has left a question open, which the updater's own 'e' must not answer
TEST_F(EmonTxVisitorBlock, OpenQuestionCancelledBeforeTheBootloader) {
  this->server_.firmware = valid_firmware();
  ASSERT_EQ(this->visitor_sends_("e\n"), "e\n");
  ASSERT_TRUE(this->start_());
  this->run_task_();  // no bootloader answers
  EXPECT_EQ(this->take_tx_().substr(0, 8), "#\ne\r\ny\r\n");
  this->run_hub_();
  EXPECT_FALSE(this->sut_.is_paused());
  EXPECT_NE(this->visitor_sends_("a230\n").find("a230\n"), std::string::npos);
}

TEST_F(EmonTxVisitorBlock, BootloaderSequenceWithASharedUart) {
  TimedUART uart;
  this->sut_.set_uart_parent(&uart);
  this->server_.firmware = valid_firmware();
  uint32_t claimed_at = 0;
  task.on_wait = [this, &claimed_at]() {
    this->update_.loop();
    claimed_at = millis();
  };
  ASSERT_TRUE(this->start_());
  this->run_task_();
  expect_writes(uart.writes, claimed_at, {{270, "#\n"}, {270, "e\r\n"}, {500, "y\r\n"}});
  // The next write is the first one to the bootloader
  ASSERT_GT(uart.writes.size(), 3u);
  EXPECT_GE(uart.writes[3].at - uart.writes[2].at, 5000u);
  this->sut_.set_uart_parent(&this->uart_);
}

// Without the option the sequence is the one from before it: no '#' and no wait before the line feed
TEST_F(EmonTxVisitorBlock, BootloaderSequenceWithoutASharedUart) {
  TimedUART uart;
  EmonTx hub;
  hub.set_uart_parent(&uart);
  EmonTxUpdate updater;
  updater.set_emontx(&hub);
  updater.set_http_request_parent(&this->server_);
  updater.set_bootloader_timeout(5000);
  updater.setup();
  this->server_.firmware = valid_firmware();
  uint32_t claimed_at = 0;
  task.on_wait = [&updater, &claimed_at]() {
    updater.loop();
    claimed_at = millis();
  };
  ASSERT_TRUE(updater.start_flash(URL, nullptr));
  task.function(task.param);
  updater.loop();
  expect_writes(uart.writes, claimed_at, {{0, "\n"}, {250, "e\r\n"}, {500, "y\r\n"}});
  ASSERT_GT(uart.writes.size(), 3u);
  EXPECT_GE(uart.writes[3].at - uart.writes[2].at, 5000u);
  cancel_timers(&hub);
}

}  // namespace esphome::emontx::testing

#endif  // USE_EMONTX_SHARED_UART
#endif  // USE_HOST
