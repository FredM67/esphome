#pragma once

#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/helpers.h"
#include "esphome/core/string_ref.h"
#include "esphome/core/line_reader.h"
#include "esphome/components/uart/uart.h"
#include "esphome/components/json/json_util.h"

#ifdef USE_EMONTX_SHARED_UART
#include "command_sender.h"
#endif

#include <atomic>

#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_EMONTX_VERSION_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif

#ifdef USE_EMONTX_SHARED_UART
namespace esphome::api {
class APIConnection;
}  // namespace esphome::api
namespace esphome::serial_proxy {
class SerialProxy;
}  // namespace esphome::serial_proxy
#endif

namespace esphome::emontx {

#ifdef USE_EMONTX_SHARED_UART
class SharedUART;
#endif

/// Maximum line length in characters
static constexpr size_t MAX_LINE_LENGTH = 1024;
/// The emonTx joins bytes received while a command is pending into that command, so the next one waits
static constexpr uint32_t COMMAND_GAP_MS = 250;
#ifdef USE_EMONTX_VERSION
/// Without a reply, 'v' is sent again every VERSION_RETRY_FRAMES data lines, VERSION_MAX_ATTEMPTS times in all
static constexpr uint8_t VERSION_RETRY_FRAMES = 2;
static constexpr uint8_t VERSION_MAX_ATTEMPTS = 3;
#endif
#ifdef USE_EMONTX_SHARED_UART
/// The gap between two lines of the hub on a shared UART. Longer than the emonTx needs: the hub counts from its write,
/// the emonTx from the reception and on its own clock, and a line that comes too early is joined to the one before.
static constexpr uint32_t SENDER_GAP_MS = COMMAND_GAP_MS + 20;
/// A version retry waits for a quiet visitor, but not longer than this
static constexpr uint32_t VERSION_RETRY_MAX_WAIT_MS = 10000;
/// The client of the shared UART reads this line once when its commands start to be dropped, in a pause or a block
static constexpr char VISITOR_DROP_NOTICE[] = "ESPHome: the port is paused, commands are dropped";
#endif

enum class LockOnReboot : uint8_t {
  LOCK_ON_REBOOT_NEVER,
  LOCK_ON_REBOOT_ALWAYS,
  LOCK_ON_REBOOT_AUTO,  // Only when the emonTx reports firmware v1.2.0 or later
};

/**
 * @class EmonTx
 * @brief Main class for the EmonTx component.
 *
 * The EmonTx processes incoming data frames via UART,
 * extracts tags and values, and publishes them to registered sensors.
 */
class EmonTx final : public Component, public uart::UARTDevice {
#ifdef USE_EMONTX_VERSION_TEXT_SENSOR
  SUB_TEXT_SENSOR(version)
#endif
 public:
  EmonTx() = default;

  void loop() override;
  void setup() override;
  void dump_config() override;
  void on_shutdown() override;

  template<typename F> void add_on_json_callback(F &&callback) { this->json_callbacks_.add(std::forward<F>(callback)); }

  template<typename F> void add_on_data_callback(F &&callback) { this->data_callbacks_.add(std::forward<F>(callback)); }

#ifdef USE_EMONTX_VERSION_CALLBACK
  template<typename F> void add_on_version_callback(F &&callback) {
    this->version_callbacks_.add(std::forward<F>(callback));
  }
#endif

  // Send command to emonTx via UART; with a shared UART it waits in the queue for its turn
  void send_command(const char *command);
  void send_command(const std::string &command) { this->send_command(command.c_str()); }

  /// Stop reading the UART and sending commands, so another component can use it.
  /// Atomic, so it can be called from any task. Hold the pause for at least one loop() pass.
  void set_paused(bool paused) { this->paused_.store(paused, std::memory_order_relaxed); }

#ifdef USE_EMONTX_VERSION_CALLBACK
  /// True while paused by set_paused() or while the UART is claimed.
  bool is_paused() const {
    return this->paused_.load(std::memory_order_relaxed) || this->uart_claimed_.load(std::memory_order_relaxed);
  }

  /// Takes the UART for exclusive use: false when the hub is paused. Unlike set_paused(), the claim is not
  /// released by set_paused(false), only by release_uart(). Main loop only, for a single claiming component:
  /// nothing of the hub is under way then, and a pause set after this check is a pause during the claim.
  bool try_claim_uart() {
    if (this->paused_.load(std::memory_order_relaxed)) {
      return false;
    }
    this->uart_claimed_.store(true, std::memory_order_relaxed);
    return true;
  }
  void release_uart() { this->uart_claimed_.store(false, std::memory_order_relaxed); }
#else
  bool is_paused() const { return this->paused_.load(std::memory_order_relaxed); }
#endif

  /// Lock the emonTx ('emonlock') before a reboot, so serial garbage during the reboot is not taken
  /// as a command, and unlock it after boot. Needs emonTx firmware v1.2.0 or later, which AUTO checks.
  void set_lock_on_reboot(LockOnReboot lock_on_reboot) { this->lock_on_reboot_ = lock_on_reboot; }

#ifdef USE_EMONTX_SHARED_UART
  /// The UART that gets a copy of every line while a client is subscribed to `proxy`, which serves it
  void set_shared_uart(SharedUART *shared) { this->shared_uart_ = shared; }
  void set_serial_proxy(serial_proxy::SerialProxy *proxy) { this->serial_proxy_ = proxy; }
  bool has_shared_uart() const { return this->shared_uart_ != nullptr; }

  /// When the client has changed or left, empties the shared UART and drops its partial line and its queued commands,
  /// so nobody reads another client's lines or completes its commands.
  void check_client();
  /// Takes what the client wrote to the shared UART.
  void on_visitor_write(const uint8_t *data, size_t len);
  /// While blocked, what the client writes is dropped. The end of the block asks for the firmware version again.
  void set_visitors_blocked(bool blocked);
#endif

#ifdef USE_SENSOR
  /// Route the JSON value under `tag_name` (a string literal) to `sensor`
  SLOT_LIST_REQUIRES(EMONTX_SENSOR_COUNT)
  void register_sensor(const char *tag_name, sensor::Sensor *sensor) { this->sensors_.push_back({tag_name, sensor}); }
#endif

 protected:
  void parse_json_(const char *data, size_t len);
  void unlock_();
  void write_command_(const char *command);
#ifdef USE_EMONTX_SHARED_UART
  void queue_command_(const char *command, bool from_visitor);
  /// Drops what waits for the wire and logs each queued command, and drops the visitor's partial line. The hub's own
  /// work stays due.
  void drop_commands_(const LogString *why);
  /// Drops the visitor's commands that wait for the wire and logs each; the next visitor command is a new client's.
  void drop_visitor_commands_(const LogString *why);
  /// Writes the line that is due now, if any.
  void send_next_();
  /// Waits, for two gaps at most, until 'emonlock' may be written; false when it may not.
  bool wait_for_lock_();
  /// True while AUTO still has to send 'emonunlock' to firmware that supports it, due or not.
  bool auto_unlock_owed_() const;
  bool unlock_due_() const;
  /// The hub's own command that is due, or nullptr
  const char *own_command_(uint32_t now, bool &line_feed_first) const;
  void copy_to_client_(const char *line, size_t len);
#endif
#ifdef USE_EMONTX_VERSION
  bool wants_version_() const {
#ifdef USE_EMONTX_VERSION_TEXT_SENSOR
    if (this->version_text_sensor_ != nullptr)
      return true;
#endif
#ifdef USE_EMONTX_VERSION_CALLBACK
    if (!this->version_callbacks_.empty())
      return true;
#endif
    return this->lock_on_reboot_ == LockOnReboot::LOCK_ON_REBOOT_AUTO;
  }
  void request_version_();
  void send_version_request_();
#ifdef USE_EMONTX_SHARED_UART
  /// send_next_() sends the retry once the visitor is quiet.
  void mark_version_retry_due_();
#endif
  void parse_msg_number_(const char *line, size_t len);
  void parse_version_line_(const char *line, size_t len);
#endif

  LazyCallbackManager<void(JsonObject, StringRef)> json_callbacks_;
  LazyCallbackManager<void(StringRef)> data_callbacks_;
#ifdef USE_EMONTX_VERSION_CALLBACK
  LazyCallbackManager<void(StringRef)> version_callbacks_;
#endif
#ifdef USE_EMONTX_SHARED_UART
  SharedUART *shared_uart_{nullptr};
  serial_proxy::SerialProxy *serial_proxy_{nullptr};
  api::APIConnection *client_{nullptr};  // Only compared, the connection may be gone
  bool shared_uart_full_{false};         // The last line did not fit, which has been logged
  bool queue_full_{false};               // The last command did not fit, which has been logged
  bool visitor_dropped_{false};          // Visitor commands were dropped in this pause or block, which has been logged
  bool visitor_rejected_{false};         // The visitor's last line was not a command, which has been logged
  bool visitors_blocked_{false};
  bool shut_down_{false};         // on_shutdown() was called; nothing may follow the lock
  bool boot_unlock_owed_{false};  // ALWAYS has not sent 'emonunlock' yet
#ifdef USE_EMONTX_VERSION
  bool version_owed_{false};  // A version request has not been sent yet
  bool version_retry_due_{false};
  uint32_t version_retry_due_at_{0};
  bool version_reply_running_{false};  // The rest of the reply may still follow the version line
  uint32_t version_line_at_{0};
#endif
#endif
  std::atomic<bool> paused_{false};
#ifdef USE_EMONTX_VERSION_CALLBACK
  std::atomic<bool> uart_claimed_{false};
#endif
  bool was_paused_{false};
  LockOnReboot lock_on_reboot_{LockOnReboot::LOCK_ON_REBOOT_NEVER};
#ifdef USE_EMONTX_VERSION
  bool lock_supported_{false};      // The last version reported is v1.2.0 or later
  bool unlock_sent_{false};         // AUTO has sent 'emonunlock' since boot
  uint8_t version_frames_left_{0};  // Data lines still to wait for a version reply; 0 when none is owed
  uint32_t last_msg_number_{0};
#endif
  LineReader<MAX_LINE_LENGTH + 1> line_reader_;
#ifdef USE_EMONTX_SHARED_UART
  VisitorLineCollector collector_;
  CommandSender sender_;
#endif
#ifdef USE_SENSOR
  // Last, so the inline storage does not push the other members past short load offsets
  [[no_unique_address]] SlotList<std::pair<const char *, sensor::Sensor *>, EMONTX_SENSOR_COUNT> sensors_;
#endif
};

}  // namespace esphome::emontx
