#pragma once
#include "esphome/core/component.h"
namespace esphome { namespace uart {
enum { UART_CONFIG_PARITY_NONE };
// Bytes become available at their arrival time. Blocking reads give up after 100 ms, as in
// ESPHome 2026.12.2 (uart_component.cpp check_read_timeout_), leaving the target untouched.
struct UARTDevice {
  std::deque<std::pair<uint32_t, uint8_t>> rx;
  std::vector<std::vector<uint8_t>> tx;
  size_t available() { size_t n = 0; for (auto &b : rx) { if (b.first > fake_ms) break; n++; } return n; }
  bool wait_(size_t len) {
    uint32_t start = fake_ms;
    while (available() < len) { if (fake_ms - start > 100) return false; fake_ms++; }
    return true;
  }
  bool read_array(uint8_t *d, size_t len) {
    if (len > 1000000 || !wait_(len)) return false;
    while (len--) { *d++ = rx.front().second; rx.pop_front(); }
    return true;
  }
  bool read_byte(uint8_t *d) { return read_array(d, 1); }
  void write_array(const uint8_t *d, size_t len) { tx.emplace_back(d, d + len); }
  void flush() {}
  void check_uart_settings(int, int, int, int) {}
};
} }
