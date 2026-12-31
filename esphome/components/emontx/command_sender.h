#pragma once

#include "esphome/core/defines.h"

#ifdef USE_EMONTX_SHARED_UART

#include "command_queue.h"

#include <cstddef>
#include <cstdint>

namespace esphome::emontx {

/// A visitor is quiet this long after its last command
static constexpr uint32_t VISITOR_QUIET_MS = 5000;
/// A question of the emonTx may last this long. The emonTx gives up after 30 s, but counts from the reception and on
/// its own clock: a cancel line too many does no harm, a missing one lets a command answer the question.
static constexpr uint32_t QUESTION_TIMEOUT_MS = 32000;
/// Cancels an open question of the emonTx
static constexpr char CANCEL_LINE[] = "#";

/// Decides what goes on the wire next: the hub's own command, then the queued commands, SENDER_GAP_MS apart, with a
/// cancel line before a command that could otherwise answer an open question of the emonTx.
class CommandSender {
 public:
  enum class Sent : uint8_t {
    NOTHING,
    PREFIX,  ///< A cancel line or a line feed; the command it belongs to follows
    OWN,
    QUEUED,
  };

  /// Queues a command; see CommandQueue::push().
  bool push(const char *command, bool from_visitor) { return this->queue_.push(command, from_visitor); }

  /// What to write now. `own` is the hub's own command that is due (a string literal), or nullptr. Unless the result is
  /// NOTHING, the caller writes `line`, valid until the next call, followed by a line feed. With `hold_queue`, only the
  /// hub's own commands go out; a queued command already staged waits too, and they overtake it.
  Sent poll(uint32_t now, const char *own, bool line_feed_first, bool hold_queue, const char *&line);

  /// Takes the next queued command off without sending it, a staged one first; nullptr when there is none. Valid until
  /// the next call.
  const char *take_queued();

  /// Takes the visitor's next command off without sending it, a staged one first; false when there is none.
  bool take_visitor_command(QueuedCommand &command);

  /// Drops the queue and a staged command; returns how many queued commands were dropped, a staged one included.
  size_t clear();

  /// Drops the visitor's queued and staged commands; the next visitor command is a new client's.
  void client_changed();

  /// True when no visitor command was sent in the last VISITOR_QUIET_MS.
  bool visitor_quiet(uint32_t now) const {
    return !this->visitor_sent_ || now - this->visitor_sent_at_ >= VISITOR_QUIET_MS;
  }

  /// True while a queued command, the visitor's or not, may have left a question open.
  bool question_may_be_open(uint32_t now) const {
    return this->question_open_ && now - this->question_at_ < QUESTION_TIMEOUT_MS;
  }

  /// How long until the next line may be sent.
  uint32_t gap_left(uint32_t now) const;

 protected:
  /// Forgets times that have run out, so that they stay so when millis() wraps.
  void expire_(uint32_t now);
  /// Returns the staged command, or the candidate that needs no prefix.
  Sent send_(uint32_t now, Sent kind, const char *&line);

  CommandQueue queue_;
  /// The last queued command taken off the queue, staged or returned
  QueuedCommand command_{};
  const char *own_{nullptr};
  uint32_t line_sent_at_{0};
  uint32_t visitor_sent_at_{0};
  uint32_t question_at_{0};
  /// OWN or QUEUED while a command waits behind its prefix
  Sent staged_{Sent::NOTHING};
  bool line_sent_{false};
  bool visitor_sent_{false};
  bool question_open_{false};
  /// The owner of the question is a visitor, not the yaml
  bool question_from_visitor_{false};
  /// The client that sent the last visitor command is still the current one
  bool same_client_{false};
};

}  // namespace esphome::emontx

#endif  // USE_EMONTX_SHARED_UART
