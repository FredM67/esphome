#include "emontx.h"

#ifdef USE_EMONTX_SHARED_UART

#include "shared_uart.h"
#include "esphome/components/serial_proxy/serial_proxy.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::emontx {

ESPHOME_LOG_TAG(TAG, "emontx");

// send_next_() tells the two apart by their address
static constexpr char UNLOCK_COMMAND[] = "emonunlock";
#ifdef USE_EMONTX_VERSION
static constexpr char VERSION_COMMAND[] = "v";
#endif

void EmonTx::check_client() {
  if (this->serial_proxy_ == nullptr)
    return;
  api::APIConnection *client = this->serial_proxy_->get_api_connection();
  if (client == this->client_)
    return;
  this->client_ = client;
  this->collector_.reset();
  this->visitor_rejected_ = false;
  this->shared_uart_->clear();
  this->drop_visitor_commands_(LOG_STR("its client has left"));
}

void EmonTx::drop_visitor_commands_(const LogString *why) {
  QueuedCommand command;
  while (this->sender_.take_visitor_command(command)) {
    ESP_LOGW(TAG, "Not sending command, %s: %s", LOG_STR_ARG(why), command.text);
  }
  this->sender_.client_changed();
}

void EmonTx::on_visitor_write(const uint8_t *data, size_t len) {
  this->check_client();
  // Checked for each command: an automation on a warning logged here may pause the hub or block the visitors
  const auto drop_reason = [this]() -> const LogString * {
    if (this->is_paused())
      return LOG_STR("UART is paused");
    return this->visitors_blocked_ ? LOG_STR("it is blocked") : nullptr;
  };
  const LogString *why = drop_reason();
  for (size_t i = 0; i < len; i++) {
    const char *command = this->collector_.feed(data[i]);
    if (this->collector_.rejected() != this->visitor_rejected_) {
      this->visitor_rejected_ = !this->visitor_rejected_;
      if (this->visitor_rejected_) {
        ESP_LOGW(TAG, "Dropping a line of the serial client, too long or not printable ASCII");
      }
    }
    if (command == nullptr)
      continue;
    const LogString *reason = drop_reason();
    if (reason == nullptr) {
      this->queue_command_(command, true);
    } else {
      why = reason;
    }
  }
  if (why == nullptr)
    why = drop_reason();
  if (why == nullptr)
    return;
  // The rest of a command cut here must not run later
  this->collector_.drop();
  if (!this->visitor_dropped_) {
    this->visitor_dropped_ = true;
    ESP_LOGW(TAG, "Dropping commands of the serial client, %s", LOG_STR_ARG(why));
    // Not from the emonTx: without it the client cannot tell why no reply comes
    this->shared_uart_->inject_line(VISITOR_DROP_NOTICE, sizeof(VISITOR_DROP_NOTICE) - 1);
  }
}

void EmonTx::set_visitors_blocked(bool blocked) {
  if (this->shared_uart_ == nullptr || blocked == this->visitors_blocked_)
    return;
  this->visitors_blocked_ = blocked;
  this->visitor_dropped_ = false;
  if (blocked) {
    this->collector_.drop();
    // Also gives a question the visitor left open to nobody, so a command after the block can't answer it
    this->drop_visitor_commands_(LOG_STR("the serial client is blocked"));
    return;
  }
#ifdef USE_EMONTX_VERSION
  if (this->wants_version_() && !this->version_owed_)
    this->request_version_();
#endif
}

void EmonTx::queue_command_(const char *command, bool from_visitor) {
  if (this->shut_down_) {
    ESP_LOGW(TAG, "Not sending command, shutting down: %s", command);
    return;
  }
  if (this->sender_.push(command, from_visitor)) {
    this->queue_full_ = false;
  } else if (command_length(command) == 0) {
    ESP_LOGW(TAG, "Not sending malformed command");
  } else if (!this->queue_full_) {
    this->queue_full_ = true;
    ESP_LOGW(TAG, "Command queue full, dropping: %s", command);
  }
}

void EmonTx::drop_commands_(const LogString *why) {
  while (const char *command = this->sender_.take_queued()) {
    ESP_LOGW(TAG, "Not sending command, %s: %s", LOG_STR_ARG(why), command);
  }
  this->sender_.clear();  // The hub's own staged command
  this->collector_.drop();
}

bool EmonTx::auto_unlock_owed_() const {
#ifdef USE_EMONTX_VERSION
  return this->lock_on_reboot_ == LockOnReboot::LOCK_ON_REBOOT_AUTO && this->lock_supported_ && !this->unlock_sent_;
#else
  return false;
#endif
}

bool EmonTx::unlock_due_() const {
#ifdef USE_EMONTX_VERSION
  if (this->lock_on_reboot_ == LockOnReboot::LOCK_ON_REBOOT_AUTO)
    return this->auto_unlock_owed_() && !this->version_reply_running_;
#endif
  return this->boot_unlock_owed_;
}

const char *EmonTx::own_command_(uint32_t now, bool &line_feed_first) const {
  // The line feed ends any boot noise or pending input
  line_feed_first = true;
  if (this->boot_unlock_owed_)
    return UNLOCK_COMMAND;
#ifdef USE_EMONTX_VERSION
  if (this->version_owed_)
    return VERSION_COMMAND;
  if (this->unlock_due_()) {
    line_feed_first = false;
    return UNLOCK_COMMAND;
  }
  // Not between a visitor's command and its confirmation, unless the visitor is never quiet
  if (this->version_retry_due_ &&
      (this->sender_.visitor_quiet(now) || now - this->version_retry_due_at_ >= VERSION_RETRY_MAX_WAIT_MS))
    return VERSION_COMMAND;
#endif
  return nullptr;
}

bool EmonTx::wait_for_lock_() {
  // Firmware without lock support takes 'emonlock' for the bootloader command
  if (this->was_paused_) {
    ESP_LOGW(TAG, "Not locking emonTx before shutdown, its firmware may have changed during the pause");
    return false;
  }
  // Blocks, since neither loop() nor, on a forced reboot, teardown() follows
  delay(this->sender_.gap_left(millis()));
  if (!this->is_paused() && this->sender_.question_may_be_open(millis())) {
    this->write_str(CANCEL_LINE);
    this->write_byte('\n');
    delay(SENDER_GAP_MS);
  }
  // Another task may have paused the hub during the wait
  if (this->is_paused()) {
    ESP_LOGW(TAG, "Not locking emonTx before shutdown, UART is paused");
    return false;
  }
  return true;
}

void EmonTx::send_next_() {
  // A callback may have paused the hub in this pass
  if (this->is_paused() || this->shut_down_)
    return;
  const uint32_t now = millis();
#ifdef USE_EMONTX_VERSION
  if (now - this->version_line_at_ >= COMMAND_GAP_MS)
    this->version_reply_running_ = false;
#endif
  bool line_feed_first;
  const char *own = this->own_command_(now, line_feed_first);
  const char *line;
  // A still locked emonTx may refuse a queued command. The unlock falls due COMMAND_GAP_MS after the version line, so
  // the queue is not held for long.
  switch (this->sender_.poll(now, own, line_feed_first, this->auto_unlock_owed_(), line)) {
    case CommandSender::Sent::NOTHING:
      return;
    case CommandSender::Sent::PREFIX:
      this->write_str(line);
      this->write_byte('\n');
      return;
    case CommandSender::Sent::QUEUED:
      break;
    case CommandSender::Sent::OWN:
      // The command chosen when its prefix went out, which `own` need not be any more
      if (line == UNLOCK_COMMAND) {
        // Firmware without lock support takes it for the bootloader command, and the version may have changed since.
        // After a new version line the unlock comes due again.
        if (!this->unlock_due_())
          return;
        ESP_LOGI(TAG, "Unlocking emonTx");
        this->boot_unlock_owed_ = false;
      }
#ifdef USE_EMONTX_VERSION
      if (line == UNLOCK_COMMAND) {
        this->unlock_sent_ = true;
      } else {
        // The first request starts the count of the data lines, a retry goes on with it
        if (this->version_owed_)
          this->version_frames_left_ = VERSION_RETRY_FRAMES * VERSION_MAX_ATTEMPTS;
        this->version_owed_ = false;
        this->version_retry_due_ = false;
      }
#endif
      break;
  }
  this->write_command_(line);
}

}  // namespace esphome::emontx

#endif  // USE_EMONTX_SHARED_UART
