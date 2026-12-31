#include "command_sender.h"

#ifdef USE_EMONTX_SHARED_UART

#include "emontx.h"

namespace esphome::emontx {

CommandSender::Sent CommandSender::poll(uint32_t now, const char *own, bool line_feed_first, bool hold_queue,
                                        const char *&line) {
  this->expire_(now);
  if (this->gap_left(now) != 0)
    return Sent::NOTHING;
  const bool hold_staged = hold_queue && this->staged_ == Sent::QUEUED;
  if (this->staged_ != Sent::NOTHING && !hold_staged) {
    const Sent staged = this->staged_;
    this->staged_ = Sent::NOTHING;
    return this->send_(now, staged, line);
  }

  Sent kind;
  if (own != nullptr) {
    kind = Sent::OWN;
    this->own_ = own;
  } else {
    const QueuedCommand *front = hold_queue ? nullptr : this->queue_.front();
    if (front == nullptr)
      return Sent::NOTHING;
    kind = Sent::QUEUED;
    this->command_ = *front;
    this->queue_.pop();
  }

  // The cancel line of the staged command, which stays staged, has closed the question and ended any pending input
  if (hold_staged)
    return this->send_(now, kind, line);

  // Only the owner of an open question may answer it; a client that has left owns none of the next one's commands
  const bool from_owner = kind == Sent::QUEUED && this->command_.from_visitor == this->question_from_visitor_ &&
                          (!this->question_from_visitor_ || this->same_client_);
  const bool cancel = this->question_may_be_open(now) && !from_owner;
  if (cancel || (kind == Sent::OWN && line_feed_first)) {
    this->staged_ = kind;
    this->line_sent_ = true;
    this->line_sent_at_ = now;
    if (cancel)
      this->question_open_ = false;
    line = cancel ? CANCEL_LINE : "";
    return Sent::PREFIX;
  }
  return this->send_(now, kind, line);
}

const char *CommandSender::take_queued() {
  if (this->staged_ == Sent::QUEUED) {
    this->staged_ = Sent::NOTHING;
    return this->command_.text;
  }
  const QueuedCommand *front = this->queue_.front();
  if (front == nullptr)
    return nullptr;
  this->command_ = *front;
  this->queue_.pop();
  return this->command_.text;
}

bool CommandSender::take_visitor_command(QueuedCommand &command) {
  if (this->staged_ == Sent::QUEUED && this->command_.from_visitor) {
    this->staged_ = Sent::NOTHING;
    command = this->command_;
    return true;
  }
  return this->queue_.take_visitor_command(command);
}

size_t CommandSender::clear() {
  const size_t staged = this->staged_ == Sent::QUEUED ? 1 : 0;
  this->staged_ = Sent::NOTHING;
  return this->queue_.clear() + staged;
}

void CommandSender::client_changed() {
  this->queue_.drop_visitor_commands();
  if (this->staged_ == Sent::QUEUED && this->command_.from_visitor)
    this->staged_ = Sent::NOTHING;
  this->same_client_ = false;
}

uint32_t CommandSender::gap_left(uint32_t now) const {
  const uint32_t elapsed = now - this->line_sent_at_;
  return this->line_sent_ && elapsed < SENDER_GAP_MS ? SENDER_GAP_MS - elapsed : 0;
}

void CommandSender::expire_(uint32_t now) {
  if (this->gap_left(now) == 0)
    this->line_sent_ = false;
  if (this->visitor_quiet(now))
    this->visitor_sent_ = false;
  if (!this->question_may_be_open(now))
    this->question_open_ = false;
}

CommandSender::Sent CommandSender::send_(uint32_t now, Sent kind, const char *&line) {
  this->line_sent_ = true;
  this->line_sent_at_ = now;
  if (kind == Sent::OWN) {
    line = this->own_;
    return kind;
  }
  line = this->command_.text;
  this->question_open_ = true;
  this->question_at_ = now;
  this->question_from_visitor_ = this->command_.from_visitor;
  if (this->command_.from_visitor) {
    this->visitor_sent_ = true;
    this->visitor_sent_at_ = now;
    this->same_client_ = true;
  }
  return kind;
}

}  // namespace esphome::emontx
#endif  // USE_EMONTX_SHARED_UART
