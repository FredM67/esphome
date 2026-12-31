#pragma once

#include "esphome/core/defines.h"

#ifdef USE_EMONTX_SHARED_UART

#include "esphome/core/helpers.h"

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace esphome::emontx {

/// The input buffer of the emonTx holds 64 bytes
static constexpr size_t COMMAND_MAX_LENGTH = 63;
static constexpr size_t COMMAND_QUEUE_DEPTH = 8;

/// The emonTx clears its input on any other byte, so a command holds printable ASCII only
inline bool is_command_byte(uint8_t byte) { return byte >= 0x20 && byte <= 0x7E; }

/// The length of a command, 0 when it is empty, too long or holds a byte no command may hold.
inline size_t command_length(const char *command) {
  size_t length = 0;
  for (; command[length] != '\0'; length++) {
    if (length == COMMAND_MAX_LENGTH || !is_command_byte(static_cast<uint8_t>(command[length])))
      return 0;
  }
  return length;
}

/// Collects the bytes a visitor writes into command lines. CR or LF ends a line. A line that is too long, or holds a
/// byte no command may hold, is dropped whole.
class VisitorLineCollector {
 public:
  /// The command this byte completes, valid until the next call, else nullptr.
  const char *feed(uint8_t byte) {
    this->at_line_start_ = byte == '\r' || byte == '\n';
    if (this->at_line_start_) {
      const bool complete = !this->skipping_ && this->length_ != 0;
      this->line_[this->length_] = '\0';
      this->length_ = 0;
      this->skipping_ = false;
      if (!complete)
        return nullptr;
      this->rejected_ = false;
      return this->line_;
    }
    if (this->skipping_)
      return nullptr;
    if (!is_command_byte(byte) || this->length_ == COMMAND_MAX_LENGTH) {
      this->skipping_ = true;
      this->rejected_ = true;
      this->length_ = 0;
      return nullptr;
    }
    this->line_[this->length_++] = static_cast<char>(byte);
    return nullptr;
  }

  /// True from a line that is too long, or holds a byte no command may hold, until the next command.
  bool rejected() const { return this->rejected_; }

  /// Forgets the partial line and, unless the last byte ended a line, skips up to the next line end.
  void drop() {
    this->length_ = 0;
    this->skipping_ = !this->at_line_start_;
  }

  /// Forgets everything and skips nothing, for a new client.
  void reset() {
    this->length_ = 0;
    this->skipping_ = false;
    this->rejected_ = false;
    this->at_line_start_ = true;
  }

 protected:
  char line_[COMMAND_MAX_LENGTH + 1];
  uint8_t length_{0};
  bool skipping_{false};
  bool rejected_{false};
  bool at_line_start_{true};
};

struct QueuedCommand {
  char text[COMMAND_MAX_LENGTH + 1];
  bool from_visitor;
};

/// The commands waiting for the wire, oldest first.
class CommandQueue {
 public:
  /// False when the queue is full, or the command is not valid, see command_length().
  bool push(const char *command, bool from_visitor) {
    const size_t length = command_length(command);
    if (length == 0)
      return false;
    QueuedCommand queued;
    std::memcpy(queued.text, command, length + 1);
    queued.from_visitor = from_visitor;
    return this->commands_.push(queued);
  }

  /// The oldest command, nullptr when there is none. Valid until the queue changes.
  const QueuedCommand *front() const { return this->commands_.empty() ? nullptr : &this->commands_.front(); }
  void pop() { this->commands_.pop(); }
  bool empty() const { return this->commands_.empty(); }

  /// Returns how many commands were dropped.
  size_t clear() {
    const size_t dropped = this->commands_.size();
    this->commands_.clear();
    return dropped;
  }

  /// Takes the visitor's oldest command off; false when there is none. The other commands keep their order.
  bool take_visitor_command(QueuedCommand &taken) {
    bool found = false;
    // One turn of the ring, as in drop_visitor_commands()
    for (size_t left = this->commands_.size(); left != 0; left--) {
      const QueuedCommand command = this->commands_.front();
      this->commands_.pop();
      if (command.from_visitor && !found) {
        taken = command;
        found = true;
      } else {
        this->commands_.push(command);
      }
    }
    return found;
  }

  /// Keeps the other commands in their order.
  void drop_visitor_commands() {
    // One turn of the ring: each command leaves the front, and those that stay join the back again
    for (size_t left = this->commands_.size(); left != 0; left--) {
      const QueuedCommand command = this->commands_.front();
      this->commands_.pop();
      if (!command.from_visitor)
        this->commands_.push(command);
    }
  }

 protected:
  StaticRingBuffer<QueuedCommand, COMMAND_QUEUE_DEPTH> commands_;
};

}  // namespace esphome::emontx

#endif  // USE_EMONTX_SHARED_UART
