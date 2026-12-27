// frame_reader.h  version 1.1.0  2026-12-28
// Collects bytes from the Toshiba bus and hands over only complete, valid messages.
// No ESPHome dependencies, so tests/ can compile it on a PC.
//
//   F0 F0 <length> <from> <to> <E0> <type1> <type2> ... <checksum> A0
//   length   = the whole message, including F0 F0 and A0
//   checksum = low byte of the sum from <length> up to the byte before the checksum
#pragma once

#include <cstdint>
#include <cstring>

namespace esphome {
namespace toshiba_uart {

class FrameReader {
 public:
  static constexpr uint8_t MIN_LENGTH = 10;   // shortest message on the bus
  static constexpr uint8_t MAX_LENGTH = 40;   // longest seen is 28 (0x1C); status is 21 (0x15)
  static constexpr uint32_t STALE_MS = 100;   // silence that means the rest is not coming (a byte takes about 4 ms)

  static constexpr uint32_t QUIET_MS = 60;

  // Call next() until it returns false after every push().
  void push(uint8_t byte, uint32_t now) {
    if (this->size_ == MAX_LENGTH)
      this->drop_(1);  // cannot happen when next() is drained; keeps the write in bounds regardless
    this->buffer_[this->size_++] = byte;
    this->last_byte_ms_ = now;
  }

  // True when a valid message is ready in frame()/length().
  bool next() {
    while (this->size_ > 0) {
      if (!this->could_be_start_()) {
        this->drop_(1);
        continue;
      }
      if (this->size_ < 3 || this->size_ < this->buffer_[2])
        return false;  // wait for the rest
      const uint8_t len = this->buffer_[2];
      if (is_valid(this->buffer_, len)) {
        memcpy(this->frame_, this->buffer_, len);
        this->length_ = len;
        this->drop_(len);
        return true;
      }
      this->reject_(len);  // then look for a good message inside the bytes already received
    }
    return false;
  }

  // Call when no bytes are waiting. Gives up on a message that was cut short.
  void expire(uint32_t now) {
    if (this->size_ > 0 && now - this->last_byte_ms_ > STALE_MS)
      this->reject_(this->size_);
  }

  // True when nobody has sent anything for a moment.
  bool quiet(uint32_t now) const { return this->size_ == 0 && now - this->last_byte_ms_ >= QUIET_MS; }

  const uint8_t *frame() const { return this->frame_; }
  uint8_t length() const { return this->length_; }

  uint32_t rejected_count() const { return this->rejected_count_; }
  const uint8_t *rejected() const { return this->rejected_; }
  uint8_t rejected_length() const { return this->rejected_length_; }

  static bool is_valid(const uint8_t *data, uint8_t len) {
    if (len < MIN_LENGTH || data[0] != 0xF0 || data[1] != 0xF0 || data[2] != len || data[len - 1] != 0xA0)
      return false;
    uint8_t sum = 0;
    for (uint8_t i = 2; i < len - 2; i++)
      sum += data[i];
    return sum == data[len - 2];
  }

 protected:
  bool could_be_start_() const {
    if (this->buffer_[0] != 0xF0)
      return false;
    if (this->size_ > 1 && this->buffer_[1] != 0xF0)
      return false;
    return this->size_ < 3 || (this->buffer_[2] >= MIN_LENGTH && this->buffer_[2] <= MAX_LENGTH);
  }

  void reject_(uint8_t len) {
    memcpy(this->rejected_, this->buffer_, len);
    this->rejected_length_ = len;
    this->rejected_count_++;
    this->drop_(1);
  }

  void drop_(uint8_t count) {
    this->size_ -= count;
    memmove(this->buffer_, this->buffer_ + count, this->size_);
  }

  uint8_t buffer_[MAX_LENGTH];
  uint8_t size_{0};
  uint32_t last_byte_ms_{0};
  uint8_t frame_[MAX_LENGTH];
  uint8_t length_{0};
  uint8_t rejected_[MAX_LENGTH];
  uint8_t rejected_length_{0};
  uint32_t rejected_count_{0};
};

}  // namespace toshiba_uart
}  // namespace esphome
