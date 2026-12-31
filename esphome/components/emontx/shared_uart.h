#pragma once

#include "esphome/core/defines.h"

#ifdef USE_EMONTX_SHARED_UART

#include "emontx.h"
#include "esphome/components/uart/uart_virtual.h"

namespace esphome::emontx {

/// Holds the longest reply of the emonTx, its help text (about 3.1 KB), when the client reads slowly
inline constexpr size_t SHARED_UART_RX_BUFFER_SIZE = 4096;

/// The UART the hub offers to a serial_proxy: the client reads the lines of the emonTx from it, and what the client
/// writes goes to the hub. Only that serial_proxy may use it. Main loop only.
class SharedUART final : public uart::VirtualUARTComponent<SHARED_UART_RX_BUFFER_SIZE> {
 public:
  explicit SharedUART(EmonTx *parent) : parent_(parent) {}

  void write_array(const uint8_t *data, size_t len) override { this->parent_->on_visitor_write(data, len); }

  /// The proxy asks before every read, so a new client is noticed before it can read an old line.
  size_t available() override {
    this->parent_->check_client();
    return VirtualUARTComponent::available();
  }

  uart::UARTFlushResult flush() override { return uart::UARTFlushResult::UART_FLUSH_RESULT_SUCCESS; }

  /// Adds the line and CR LF for the client to read. False, and nothing kept, when they do not fit.
  bool inject_line(const char *line, size_t len) {
    static constexpr uint8_t line_end[] = {'\r', '\n'};
    if (len + sizeof(line_end) > this->rx_.free_space())
      return false;
    this->inject_rx(reinterpret_cast<const uint8_t *>(line), len);
    this->inject_rx(line_end, sizeof(line_end));
    return true;
  }

  /// Drops everything the client has not read yet.
  void clear() { this->rx_.clear(); }

 protected:
  EmonTx *parent_;
};

}  // namespace esphome::emontx

#endif  // USE_EMONTX_SHARED_UART
