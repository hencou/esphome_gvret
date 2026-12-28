#pragma once

#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "esphome/components/canbus/canbus.h"

namespace esphome {
namespace canbus_gvret {

using CAN_FRAME = esphome::canbus::CanFrame;
static constexpr size_t MAX_TX_BUFFER_SIZE = 4096;
static constexpr size_t MAX_TX_FRAME_THRESHOLD = 3800;

class CommBuffer {
 public:
  size_t numAvailableBytes() const { return transmitBuffer.size(); }

  void clearBufferedBytes() { transmitBuffer.clear(); }
  void sendFrameToBuffer(const CAN_FRAME &frame, int whichBus);
  void sendFrameToBuffer(const CAN_FRAME &frame, int whichBus, uint32_t timestamp_us);
  void setUseBinarySerialComm(bool arg) { this->useBinarySerialComm = arg; }
#ifdef USE_GVRET_CANFD
  void sendFrameToBuffer(const CAN_FRAME_FD &frame, int whichBus);
#endif
  void sendBytesToBuffer(const uint8_t *bytes, size_t length);
  void sendByteToBuffer(uint8_t byte);
  void sendString(const std::string &str);
  void sendCharString(const char *str);

  struct Buffer : public std::vector<uint8_t> {
    void push_back32(uint32_t arg) {
      push_back(static_cast<uint8_t>(arg & 0xFF));
      push_back(static_cast<uint8_t>((arg >> 8) & 0xFF));
      push_back(static_cast<uint8_t>((arg >> 16) & 0xFF));
      push_back(static_cast<uint8_t>((arg >> 24) & 0xFF));
    }
    void push_back16(uint16_t arg) {
      push_back(static_cast<uint8_t>(arg & 0xFF));
      push_back(static_cast<uint8_t>((arg >> 8) & 0xFF));
    }

    int printf(const char *fmt, ...) {
      va_list args;

      va_start(args, fmt);
      const auto length = vsnprintf(nullptr, 0, fmt, args);
      va_end(args);
      if (length < 0)
        return length;

      const auto prevSize = this->size();
      this->resize(prevSize + length + 1);

      va_start(args, fmt);
      const auto ret = vsnprintf(reinterpret_cast<char *>(this->data() + prevSize), length + 1, fmt, args);
      va_end(args);

      // Remove the null terminator — only the formatted content belongs in the buffer
      this->resize(prevSize + (ret >= 0 ? ret : 0));

      return ret;
    }
  };

 protected:
  bool useBinarySerialComm{false};
  Buffer transmitBuffer;
};

}  // namespace canbus_gvret
}  // namespace esphome
